/**
 * @file  view_step.cpp
 * @brief 命令行查看器：把 STEP / BPX 文件读进来，开窗显示；也可在无窗口模式下只打印统计
 *
 * @details
 *   这是一个**参数驱动的可执行程序**，不是单元测试：跑完就退出，退出码表达结果。
 *   以前的 test_Main 挂在 CTest 上（靠注入 LIBREPX_HEADLESS 才不阻塞），既不好
 *   手动用，也让"测试清单"里混进了非用例。这里改成独立 exe：
 *
 *     view_step                     读默认件（<repo>/Tests/Cad/complex1.stp）并开窗
 *     view_step part.stp            开窗显示指定件
 *     view_step part.stp -t .2      调整三角化弦高容差（同时决定面网格与边线的精细度）
 *     view_step part.stp --headless 不开窗，只打印三角形数（CI / 脚本用）
 *
 *   路径解析：先按原样试，再按「相对仓库根 / 相对 Tests 目录 / Tests/Cad 同名件」
 *   依次试；都不存在时**不猜**，直接交给读取器报 NotFound，并把实际尝试的路径打出来。
 *
 * @note 退出码：0 成功；1 读取或网格化失败；2 命令行用法错误。
 */
#include "BpxBPXReader.h"

#include "BpxNs.h"

// 全库类型都在 BpxNs<模块名> 命名空间里，用例里直接用短名
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;


#include "BpxSTEPReader.h"
#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxViewer.h"
#include "BpxVShape.h"

#include "BpxSTLWriter.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>

#ifndef LIBREPX_DEFAULT_STEP
#define LIBREPX_DEFAULT_STEP "complex1.stp"
#endif
#ifndef LIBREPX_DATA_DIR
#define LIBREPX_DATA_DIR "Cad"
#endif

namespace
{
/// 每条边采样段数默认值（与 BpxVShape 的默认取法一致，这里取更细）
constexpr int kDefaultSegments = 16;
/// 三角化弦高容差默认值（mm）
constexpr double kDefaultDeflection = 0.1;

struct Options
{
    std::string path;
    int segments = kDefaultSegments;
    double deflection = kDefaultDeflection;
    bool headless = false;
};

/** @brief 环境变量 LIBREPX_HEADLESS=1 时强制无窗口（保留旧脚本的用法） */
bool HeadlessFromEnv()
{
    const char* value = std::getenv("LIBREPX_HEADLESS");
    return value != nullptr && std::strcmp(value, "1") == 0;
}

void PrintUsage()
{
    std::printf(
        "用法: view_step [选项] [文件.stp | 文件.bpx]\n"
        "\n"
        "不传文件时读取默认件: %s\n"
        "\n"
        "选项:\n"
        "  -s, --segments N     曲线形状的采样段数 / 曲面参数网格密度（>=1，默认 %d）\n"
        "  -t, --deflection D   三角化弦高容差 mm（>0，默认 %.3g）；面/壳/实体的\n"
        "                       边线直接取网格边界，因此这个值也决定边线的精细度\n"
        "      --headless       不建窗口，只打印三角形数\n"
        "  -h, --help           打印本帮助\n",
        LIBREPX_DEFAULT_STEP, kDefaultSegments, kDefaultDeflection);
}

/** @brief 严格解析数字参数，非法即报用法错误（返回 false） */
bool ParseInt(const char* text, int& out)
{
    if (text == nullptr || *text == '\0')
        return false;
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (end == nullptr || *end != '\0')
        return false;
    out = static_cast<int>(value);
    return true;
}

bool ParseDouble(const char* text, double& out)
{
    if (text == nullptr || *text == '\0')
        return false;
    char* end = nullptr;
    const double value = std::strtod(text, &end);
    if (end == nullptr || *end != '\0')
        return false;
    out = value;
    return true;
}

/**
 * @brief 解析命令行
 * @return false 表示用法错误；helpRequested 输出参数单独回传，避免把 -h 当错误
 */
bool ParseCommandLine(int argc, char** argv, Options& options, bool& helpRequested)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];

        if (arg == "-h" || arg == "--help")
        {
            helpRequested = true;
            return true;
        }
        if (arg == "--headless")
        {
            options.headless = true;
            continue;
        }
        if (arg == "-s" || arg == "--segments")
        {
            ++i;
            if (i >= argc || !ParseInt(argv[i], options.segments))
            {
                std::fprintf(stderr, "view_step: %s 需要一个整数参数\n", arg.c_str());
                return false;
            }
            continue;
        }
        if (arg == "-t" || arg == "--deflection")
        {
            ++i;
            if (i >= argc || !ParseDouble(argv[i], options.deflection))
            {
                std::fprintf(stderr, "view_step: %s 需要一个数值参数\n", arg.c_str());
                return false;
            }
            continue;
        }
        if (!arg.empty() && arg[0] == '-')
        {
            std::fprintf(stderr, "view_step: 未知选项 %s\n", arg.c_str());
            return false;
        }

        if (!options.path.empty())
        {
            std::fprintf(stderr, "view_step: 只能指定一个文件（已有 '%s'）\n",
                         options.path.c_str());
            return false;
        }
        options.path = arg;
    }

    if (options.segments < 1)
    {
        std::fprintf(stderr, "view_step: 采样段数必须 >= 1\n");
        return false;
    }
    if (!(options.deflection > 0.0))
    {
        std::fprintf(stderr, "view_step: 弦高容差必须为正数\n");
        return false;
    }

    if (options.path.empty())
        options.path = LIBREPX_DEFAULT_STEP;

    return true;
}

/** @brief 文件是否存在（只用于候选路径筛选，不做内容判断） */
bool FileExists(const std::string& path)
{
    if (path.empty())
        return false;
    std::FILE* file = std::fopen(path.c_str(), "rb");
    if (file == nullptr)
        return false;
    std::fclose(file);
    return true;
}

std::string ParentDir(const std::string& path)
{
    const std::size_t slash = path.find_last_of("/\\");
    if (slash == std::string::npos)
        return std::string();
    return path.substr(0, slash);
}

std::string FileName(const std::string& path)
{
    const std::size_t slash = path.find_last_of("/\\");
    if (slash == std::string::npos)
        return path;
    return path.substr(slash + 1);
}

/**
 * @brief 把用户给的路径落到一个真实存在的文件上
 *
 * @details
 *   依次尝试「原样 / 相对仓库根 / 相对 Tests 目录 / Tests/Cad 下的同名件」。
 *   全不命中就原样返回——让读取器报 NotFound，而不是在这里猜测或改写路径。
 */
std::string ResolvePath(const std::string& given)
{
    const std::string dataDir = LIBREPX_DATA_DIR;
    const std::string testsDir = ParentDir(dataDir);   // <repo>/Tests
    const std::string repoRoot = ParentDir(testsDir);  // <repo>

    const std::string candidates[] = {
        given,
        repoRoot + "/" + given,
        testsDir + "/" + given,
        dataDir + "/" + FileName(given)};
    for (const std::string& candidate : candidates)
        if (FileExists(candidate))
            return candidate;

    return given;
}

/** @brief 按扩展名选读取器；返回是否成功，失败时已打印状态与日志 */
bool LoadShape(const std::string& path, BpxShape& outShape)
{
    const std::string extension = FileName(path);
    const bool isBpx = extension.size() > 4 &&
                       extension.compare(extension.size() - 4, 4, ".bpx") == 0;

    if (isBpx)
    {
        BpxBPXReader reader;
        BpxResult<BpxShape> result = reader.ReadFile(path);
        if (!result.IsOk())
        {
            std::fprintf(stderr, "read failed: %s\n  path: %s\n",
                         BpxStatusMessage(result.Status()), path.c_str());
            return false;
        }
        outShape = result.Value();
        return true;
    }

    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(path);
    if (!result.IsOk())
    {
        std::fprintf(stderr, "read failed: %s\n  path: %s\n",
                     BpxStatusMessage(result.Status()), path.c_str());
        const std::string log = reader.Log().ToString();
        if (!log.empty())
            std::fprintf(stderr, "%s\n", log.c_str());
        return false;
    }
    outShape = result.Value();
    return true;
}
}  // namespace

int main(int argc, char** argv)
{
    Options options;
    bool helpRequested = false;

    if (!ParseCommandLine(argc, argv, options, helpRequested))
    {
        PrintUsage();
        return 2;
    }
    if (helpRequested)
    {
        PrintUsage();
        return 0;
    }

    const std::string path = ResolvePath(options.path);
    const bool headless = options.headless || HeadlessFromEnv();

    try
    {
        BpxShape shape;
        if (!LoadShape(path, shape))
            return 1;

        BpxVShape visual(shape, options.segments, options.deflection);
        BpxVProperty vP;
        
        vP.SetFaceColor({0.8,0.8,0.8});
        vP.SetLineColor({0,0,0});
        vP.SetMeshLineColor({0,0,0});
        vP.SetShowMeshLines(false);
        
        visual.SetProperty(vP);

        if (!visual.Mesh().HasGeometry() || visual.Mesh().TriangleCount() == 0)
        {
            std::fprintf(stderr, "空几何: 没有任何三角形\n  path: %s\n", path.c_str());
            return 1;
        }

        if (headless)
        {
            std::printf("file: %s\n", path.c_str());
            std::printf("headless: %zu triangles\n", visual.Mesh().TriangleCount());
            return 0;
        }

        std::printf("file: %s\n", path.c_str());
        std::printf("triangles: %zu  (segments=%d, deflection=%.4g)\n",
                    visual.Mesh().TriangleCount(), options.segments, options.deflection);

        BpxViewer viewer;
        viewer.Display(visual);

        BpxSTLWriter stlWriter;
        stlWriter.WriteFile("out.stl", shape);

        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "view_step: %s\n", error.what());
        return 1;
    }
}
