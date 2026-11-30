#include "aubo_sdk/rpc.h"
#include "math.h"
#include <fstream>
#include <getopt.h>
#include <iomanip>
#include <map>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace arcs::common_interface;
using namespace arcs::aubo_sdk;

// clang-format off

// 模板函数：打印单个变量的值和名称
template <typename T> void printSingle(T param, std::string name) {
  std::cout << name << ": " << param << std::endl;
}

// 模板函数: 打印类型为std::vector<T>的变量
template <typename T> void printVec(std::vector<T> param, std::string name) {
  std::cout << name << ": ";

  for (int i = 0; i < param.size(); i++) {
    std::cout << param.at(i);
    if (i != param.size() - 1) {
      std::cout << ",";
    }
  }
  std::cout << std::endl;
}

// 模板函数: 打印类型为 std::vector<std::vector<T>> 的变量
template <typename T> void print2Vec(std::vector<T> param, std::string name) {
  std::cout << name << ": " << std::endl;
  for (size_t i = 0; i < param.size(); i++) {
    std::cout << "  第" << i + 1 << "组: ";
    for (size_t j = 0; j < param.at(i).size(); j++) {
      std::cout << param.at(i).at(j);

      if (j != param.at(i).size() - 1) {
        std::cout << ",";
      } else {
        std::cout << std::endl;
      }
    }

    if ((param.size() - 1) == i) {
      std::cout << std::endl;
    }
  }
}

void examplePoseTrans(RpcClientPtr impl) {
  // B相对于A的位姿
  std::vector<double> F_B_A = {0.2, 0.5, 0.1, 1.57, 0, 0};
  // C相对于B的位姿
  std::vector<double> F_C_B = {0.2, 0.5, 0.6, 1.57, 0, 0};

  // 接口调用: 位姿变换获得C相对于A的位姿
  auto F_C_A = impl->getMath()->poseTrans(F_B_A, F_C_B);

  printVec<double>(F_C_A, "poseTrans");
}

void examplePoseTransInv(RpcClientPtr impl) {
  // C相对于A的位姿
  std::vector<double> F_C_A = {0.4, -0.0996016, 0.600478, 3.14, 0, 0};
  // C相对于B的位姿
  std::vector<double> F_C_B = {0.2, 0.5, 0.6, 1.57, 0, 0};
  // 接口调用: 位姿逆变换获得B相对于A的位姿
  auto F_B_A = impl->getMath()->poseTransInv(F_C_A, F_C_B);

  printVec<double>(F_B_A, "poseTransInv");
}

void examplePoseInverse(RpcClientPtr impl, const std::vector<double>& pose) {
  // 接口调用: 获取位姿的逆
  auto result = impl->getMath()->poseInverse(pose);

  printVec<double>(result, "poseInverse");

  // 输出详细的计算结果
  std::cout << "输入位姿: [";
  for (size_t i = 0; i < pose.size(); i++) {
    std::cout << pose[i];
    if (i != pose.size() - 1) {
      std::cout << ", ";
    }
  }
  std::cout << "]" << std::endl;

  std::cout << "逆位姿: [";
  for (size_t i = 0; i < result.size(); i++) {
    std::cout << result[i];
    if (i != result.size() - 1) {
      std::cout << ", ";
    }
  }
  std::cout << "]" << std::endl;
}

void examplePoseDistance(RpcClientPtr impl) {
  std::vector<double> p1 = {0.1, 0.3, 0.1, 0.3142, 0.0, 1.571};
  std::vector<double> p2 = {0.2, 0.5, 0.6, 0, -0.172, 0.0};

  // 接口调用: 获得两个位姿的位置距离
  auto result = impl->getMath()->poseDistance(p1, p2);

  printSingle(result, "poseDistance");
}

void examplePoseEqual(RpcClientPtr impl) {
  std::vector<double> p1 = {0.1, 0.3, 0.1, 0.3142, 0.0, 1.571};
  std::vector<double> p2 = {0.1, 0.3, 0.1, 0.3142, 0.0, 1.5711};
  // 接口调用: 判断两个位姿是否相等
  auto result = impl->getMath()->poseEqual(p1, p2);
  printSingle(result, "poseEqual");
}

// 欧拉角转四元数
void exampleRpyToQuat(RpcClientPtr impl) {
  std::vector<double> rpy = {0.611, 0.785, 0.960};
  // 接口调用: 欧拉角转四元数
  auto quat = impl->getMath()->rpyToQuaternion(rpy);

  printVec(quat, "欧拉角 -> 四元数");
}

// 四元数转欧拉角
void exampleQuatToRpy(RpcClientPtr impl) {
  std::vector<double> quat = {0.834722, 0.0780426, 0.451893, 0.304864};
  // 接口调用: 四元数转欧拉角
  auto rpy = impl->getMath()->quaternionToRpy(quat);

  printVec(rpy, "四元数 -> 欧拉角");
}

#define LOCAL_IP "192.168.192.10"

// 解析命令行参数中的位姿
std::vector<double> parsePoseFromArgs(int argc, char **argv) {
  std::vector<double> pose;

  // 如果提供了命令行参数，使用参数作为位姿
  if (argc > 1) {
    for (int i = 1; i < argc; i++) {
      try {
        double value = std::stod(argv[i]);
        pose.push_back(value);
      } catch (const std::exception& e) {
        std::cerr << "错误: 无法解析参数 '" << argv[i] << "' 为数字" << std::endl;
        exit(1);
      }
    }

    // 检查位姿参数数量是否正确
    if (pose.size() != 6) {
      std::cerr << "错误: 位姿参数需要6个数值 (x, y, z, rx, ry, rz)，但提供了 " << pose.size() << " 个" << std::endl;
      std::cerr << "用法: " << argv[0] << " [x y z rx ry rz]" << std::endl;
      std::cerr << "示例: " << argv[0] << " 0.2 0.5 0.1 1.57 0 3.14" << std::endl;
      exit(1);
    }
  } else {
    // 如果没有提供参数，使用默认值
    pose = {0.2, 0.5, 0.1, 1.57, 0, 3.14};
    std::cout << "使用默认位姿参数: [0.2, 0.5, 0.1, 1.57, 0, 3.14]" << std::endl;
  }

  return pose;
}

// 解析位姿字符串（逗号分隔的6个数值）
std::vector<double> parsePoseString(const std::string& pose_str) {
    std::vector<double> pose;
    std::stringstream ss(pose_str);
    std::string token;

    while (std::getline(ss, token, ',')) {
        try {
            double value = std::stod(token);
            pose.push_back(value);
        } catch (const std::exception& e) {
            std::cerr << "错误: 无法解析位姿参数 '" << token << "' 为数字" << std::endl;
            exit(1);
        }
    }

    if (pose.size() != 6) {
        std::cerr << "错误: 位姿参数需要6个数值 (x, y, z, rx, ry, rz)，但提供了 " << pose.size() << " 个" << std::endl;
        exit(1);
    }

    return pose;
}

// 打印 YAML 注释格式的计算结果
void printYamlComment(const std::string& key, const std::vector<double>& v) {
    std::cout << key << ": [";
    for (size_t i = 0; i < v.size(); ++i) {
        std::cout << std::fixed << std::setprecision(6) << v[i];
        if (i + 1 < v.size()) std::cout << ", ";
    }
    std::cout << "]" << std::endl;
}

// 解析简单 YAML 文件中的位姿条目（key: [v1,v2,v3,v4,v5,v6]）
std::map<std::string, std::vector<double>> parseYamlPoses(const std::string& yaml_path) {
    std::map<std::string, std::vector<double>> poses;
    std::ifstream file(yaml_path);
    if (!file.is_open()) {
        std::cerr << "错误: 无法打开文件 " << yaml_path << std::endl;
        exit(1);
    }
    std::string line;
    while (std::getline(file, line)) {
        auto first_non_ws = line.find_first_not_of(" \t\r\n");
        if (first_non_ws == std::string::npos || line[first_non_ws] == '#') continue;

        auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        auto lb = line.find('[', colon);
        auto rb = line.find(']', lb);
        if (lb == std::string::npos || rb == std::string::npos) continue;

        std::string key = line.substr(0, colon);
        auto ks = key.find_first_not_of(" \t");
        auto ke = key.find_last_not_of(" \t");
        if (ks == std::string::npos) continue;
        key = key.substr(ks, ke - ks + 1);

        std::string vals = line.substr(lb + 1, rb - lb - 1);
        std::vector<double> pose;
        std::stringstream ss(vals);
        std::string token;
        bool ok = true;
        while (std::getline(ss, token, ',')) {
            try { pose.push_back(std::stod(token)); }
            catch (...) { ok = false; break; }
        }
        if (ok && pose.size() == 6) poses[key] = pose;
    }
    return poses;
}

// 读取 YAML 文件，计算所有相对位姿变换，并以注释格式打印
void computeAndPrintYamlTransforms(RpcClientPtr rpc_cli, const std::string& yaml_path) {
    auto poses = parseYamlPoses(yaml_path);

    std::vector<std::string> required = {
        "grasp_vision_pose", "pre_grasp2_pose", "pre_grasp1_pose", "grasp_pose",
        "place_vision_pose", "pre_place2_pose", "pre_place1_pose", "place_pose"
    };
    for (const auto& k : required) {
        if (poses.find(k) == poses.end()) {
            std::cerr << "错误: YAML文件中缺少键 '" << k << "'" << std::endl;
            return;
        }
    }

    auto math = rpc_cli->getMath();
    auto rel = [&](const std::string& from, const std::string& to) {
        return math->poseTransInv(math->poseInverse(poses[from]), math->poseInverse(poses[to]));
    };

    printYamlComment("vision_to_pre_grasp2",  rel("grasp_vision_pose", "pre_grasp2_pose"));
    printYamlComment("vision_to_pre_grasp1",  rel("grasp_vision_pose", "pre_grasp1_pose"));
    printYamlComment("vision_to_grasp",       rel("grasp_vision_pose", "grasp_pose"));
    printYamlComment("vision_to_pre_place2",  rel("place_vision_pose", "pre_place2_pose"));
    printYamlComment("vision_to_pre_place1",  rel("place_vision_pose", "pre_place1_pose"));
    printYamlComment("vision_to_place",       rel("place_vision_pose", "place_pose"));
}

// 读取 input2.yaml 格式文件，计算所有相对位姿变换
void computeAndPrintYaml2Transforms(RpcClientPtr rpc_cli, const std::string& yaml_path) {
    auto poses = parseYamlPoses(yaml_path);

    std::vector<std::string> required = {
        "grasp_vision_pose", "pre_grasp2_pose", "pre_grasp1_pose", "grasp_pose",
        "place_vision_pose", "pre_place3_pose", "pre_place2_pose", "pre_place1_pose",
        "place_pose", "place_after1_pose", "place_after2_pose"
    };
    for (const auto& k : required) {
        if (poses.find(k) == poses.end()) {
            std::cerr << "错误: YAML文件中缺少键 '" << k << "'" << std::endl;
            return;
        }
    }

    auto math = rpc_cli->getMath();
    auto rel = [&](const std::string& from, const std::string& to) {
        return math->poseTransInv(math->poseInverse(poses[from]), math->poseInverse(poses[to]));
    };

    printYamlComment("vision_to_pre_grasp2",   rel("grasp_vision_pose", "pre_grasp2_pose"));
    printYamlComment("vision_to_pre_grasp1",   rel("grasp_vision_pose", "pre_grasp1_pose"));
    printYamlComment("vision_to_grasp",        rel("grasp_vision_pose", "grasp_pose"));
    printYamlComment("vision_to_pre_place3",   rel("place_vision_pose", "pre_place3_pose"));
    printYamlComment("vision_to_pre_place2",   rel("place_vision_pose", "pre_place2_pose"));
    printYamlComment("vision_to_pre_place1",   rel("place_vision_pose", "pre_place1_pose"));
    printYamlComment("vision_to_place",        rel("place_vision_pose", "place_pose"));
    printYamlComment("vision_to_place_after1", rel("place_vision_pose", "place_after1_pose"));
    printYamlComment("vision_to_place_after2", rel("place_vision_pose", "place_after2_pose"));
}

// 坐标系变换示例函数
void exampleCoordinateTransform(RpcClientPtr rpc_cli,
                               const std::vector<double>& pose_base_B,
                               const std::vector<double>& pose_base_C) {
    std::cout << "=== 坐标系变换示例 ===" << std::endl;

    // 打印输入位姿
    std::cout << "B点在底座坐标系下的位姿 (pose_base_B): ";
    printVec(pose_base_B, "");

    std::cout << "C点在底座坐标系下的位姿 (pose_base_C): ";
    printVec(pose_base_C, "");

    // 创建Math对象
    auto math = rpc_cli->getMath();

    // 计算C相对于B的位姿
    std::cout << "计算C相对于B的位姿 (pose_B_C)..." << std::endl;
    auto pose_B_C = math->poseTransInv(math->poseInverse(pose_base_B), math->poseInverse(pose_base_C));

    std::cout << "C相对于B的位姿 (pose_B_C): ";
    printVec(pose_B_C, "");

    // 验证：将B相对于底座的位姿与C相对于B的位姿组合
    std::cout << "验证计算结果..." << std::endl;
    auto verify_pose_base_C = math->poseTrans(pose_base_B, pose_B_C);

    std::cout << "验证位姿 (应等于pose_base_C): ";
    printVec(verify_pose_base_C, "");

    // 计算误差
    double error = 0.0;
    for (size_t i = 0; i < pose_base_C.size(); ++i) {
        error += std::abs(pose_base_C[i] - verify_pose_base_C[i]);
    }

    std::cout << "计算误差: " << error << std::endl;

    if (error < 1e-6) {
        std::cout << "✓ 坐标系变换计算正确" << std::endl;
    } else {
        std::cout << "⚠ 坐标系变换计算存在误差" << std::endl;
    }

    std::cout << std::endl;
}

// 求变换前的位姿
// 求变换前的位姿（含 TCP 偏移补偿）
//
// 坐标关系：
//   tcp_pose  = poseTrans(flange_pose, tcp_offset)
//   pose_after_tcp = poseTrans(pose_before_tcp, transform)
//
// 计算步骤：
//   1. 去掉 TCP 偏移，得到法兰坐标系下的变换后位姿
//      pose_after_flange  = poseTransInv(pose_after,  tcp_offset)
//   2. 反推法兰坐标系下的变换前位姿
//      pose_before_flange = poseTransInv(pose_after_flange, transform)
//   3. 加回 TCP 偏移，得到 TCP 坐标系下的变换前位姿
//      pose_before_tcp    = poseTrans(pose_before_flange, tcp_offset)
void exampleGetPoseBeforeTransform(RpcClientPtr rpc_cli,
                                   const std::vector<double>& pose_after,
                                   const std::vector<double>& transform,
                                   const std::vector<double>& tcp_offset) {
    std::cout << "=== 求变换前的位姿 ===" << std::endl;

    auto math = rpc_cli->getMath();

    printVec(pose_after,  "变换后的位姿 (pose_after) ");
    printVec(transform,   "变换矩阵     (transform)  ");
    printVec(tcp_offset,  "TCP偏移      (tcp_offset) ");

    // 步骤1：去掉 TCP 偏移 → 法兰坐标系
    auto pose_after_flange  = math->poseTransInv(pose_after, tcp_offset);
    // 步骤2：反推法兰坐标系下的变换前位姿
    auto pose_before_flange = math->poseTransInv(pose_after_flange, transform);
    // 步骤3：加回 TCP 偏移 → TCP 坐标系
    auto pose_before        = math->poseTrans(pose_before_flange, tcp_offset);

    printVec(pose_before, "变换前的位姿 (pose_before)");

    // 验证：正向计算应还原为 pose_after
    auto verify_flange = math->poseTrans(math->poseTransInv(pose_before, tcp_offset), transform);
    auto verify        = math->poseTrans(verify_flange, tcp_offset);
    printVec(verify, "验证结果     (应等于pose_after)");

    double error = 0.0;
    for (size_t i = 0; i < pose_after.size(); ++i) {
        error += std::abs(pose_after[i] - verify[i]);
    }
    std::cout << "验证误差: " << error << std::endl;

    std::cout << std::endl;
}

// 打印使用说明
void PrintUsage(const char* program_name) {
    std::cout << "用法: " << program_name << " [选项]" << std::endl;
    std::cout << "选项:" << std::endl;
    std::cout << "  -b, --base_b      <位姿>  B点在底座坐标系下的位姿 (格式: x,y,z,rx,ry,rz)" << std::endl;
    std::cout << "  -c, --base_c      <位姿>  C点在底座坐标系下的位姿 (格式: x,y,z,rx,ry,rz)" << std::endl;
    std::cout << "  -a, --pose_after  <位姿>  变换后的位姿            (格式: x,y,z,rx,ry,rz)" << std::endl;
    std::cout << "  -t, --transform   <位姿>  变换矩阵                (格式: x,y,z,rx,ry,rz)" << std::endl;
    std::cout << "  -o, --tcp_offset  <位姿>  TCP偏移量 (默认全零)    (格式: x,y,z,rx,ry,rz)" << std::endl;
    std::cout << "  -f, --file        <路径>  读取YAML文件并计算所有相对位姿变换" << std::endl;
    std::cout << "  -2, --file2       <路径>  读取input2.yaml格式文件并计算所有相对位姿变换" << std::endl;
    std::cout << "  -h, --help                显示此帮助信息" << std::endl;
    std::cout << std::endl;
    std::cout << "示例:" << std::endl;
    std::cout << "  " << program_name << " -b 0.2,0.5,0.1,1.57,0,0 -c 0.4,1.0,0.7,3.14,0,0" << std::endl;
    std::cout << "  " << program_name << " -a 0.4,1.0,0.7,3.14,0,0 -t 0.2,0.5,0.6,1.57,0,0" << std::endl;
    std::cout << "  " << program_name << " -f config/input.yaml" << std::endl;
    std::cout << "  " << program_name << " -2 config/input2.yaml" << std::endl;
    std::cout << std::endl;
    std::cout << "默认值:" << std::endl;
    std::cout << "  如果没有指定参数，只打印当前关节角和 TCP 位姿" << std::endl;
}

int main(int argc, char **argv) {
    // 默认位姿值
    std::vector<double> pose_base_B = {0.2, 0.5, 0.1, 1.57, 0, 0};  // B相对于底座
    std::vector<double> pose_base_C = {0.4, 1.0, 0.7, 3.14, 0, 0};  // C相对于底座
    // 求变换前位姿所需的默认值
    std::vector<double> pose_after  = {0.4, 1.0, 0.7, 3.14, 0, 0};      // 变换后的位姿
    std::vector<double> transform   = {0.2, 0.5, 0.6, 1.57, 0, 0};      // 变换矩阵
    std::vector<double> tcp_offset  = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};  // TCP偏移（默认全零）
    std::string yaml_file;
    std::string yaml2_file;
    bool run_calculations = false;

    int opt;
    int option_index = 0;
    struct option long_options[] = {
        {"base_b",     required_argument, NULL, 'b'},
        {"base_c",     required_argument, NULL, 'c'},
        {"pose_after", required_argument, NULL, 'a'},
        {"transform",  required_argument, NULL, 't'},
        {"tcp_offset", required_argument, NULL, 'o'},
        {"file",       required_argument, NULL, 'f'},
        {"file2",      required_argument, NULL, '2'},
        {"help",       no_argument,       NULL, 'h'},
        {0, 0, 0, 0}
    };

    while ((opt = getopt_long(argc, argv, "b:c:a:t:o:f:2:h", long_options, &option_index)) != -1)
    {
        switch (opt)
        {
        case 'b':
            run_calculations = true;
            pose_base_B = parsePoseString(optarg);
            std::cout << "使用自定义B点位姿: ";
            printVec(pose_base_B, "");
            break;
        case 'c':
            run_calculations = true;
            pose_base_C = parsePoseString(optarg);
            std::cout << "使用自定义C点位姿: ";
            printVec(pose_base_C, "");
            break;
        case 'a':
            run_calculations = true;
            pose_after = parsePoseString(optarg);
            std::cout << "使用自定义变换后位姿: ";
            printVec(pose_after, "");
            break;
        case 't':
            run_calculations = true;
            transform = parsePoseString(optarg);
            std::cout << "使用自定义变换矩阵: ";
            printVec(transform, "");
            break;
        case 'o':
            run_calculations = true;
            tcp_offset = parsePoseString(optarg);
            std::cout << "使用自定义TCP偏移: ";
            printVec(tcp_offset, "");
            break;
        case 'f':
            yaml_file = optarg;
            break;
        case '2':
            yaml2_file = optarg;
            break;
        case 'h':
            PrintUsage(argv[0]);
            return 0;
        case '?':
            PrintUsage(argv[0]);
            return -1;
        default:
            std::cerr << "未知选项: " << (char)opt << std::endl;
            PrintUsage(argv[0]);
            return -1;
        }
    }

    if (!yaml_file.empty()) {
        auto rpc_cli_math = std::make_shared<RpcClient>();
        rpc_cli_math->setRequestTimeout(2000);
        rpc_cli_math->connect(LOCAL_IP, 30004);
        rpc_cli_math->login("aubo", "123456");
        computeAndPrintYamlTransforms(rpc_cli_math, yaml_file);
        rpc_cli_math->logout();
        rpc_cli_math->disconnect();
        return 0;
    }

    if (!yaml2_file.empty()) {
        auto rpc_cli_math = std::make_shared<RpcClient>();
        rpc_cli_math->setRequestTimeout(2000);
        rpc_cli_math->connect(LOCAL_IP, 30004);
        rpc_cli_math->login("aubo", "123456");
        computeAndPrintYaml2Transforms(rpc_cli_math, yaml2_file);
        rpc_cli_math->logout();
        rpc_cli_math->disconnect();
        return 0;
    }

  auto rpc_cli = std::make_shared<RpcClient>();
  // 接口调用: 设置 RPC 超时, 单位: ms
  rpc_cli->setRequestTimeout(1000);
  // 接口调用: 连接到 RPC 服务
  rpc_cli->connect(LOCAL_IP, 30004);
  // 接口调用: 登录
  rpc_cli->login("aubo", "123456");
  auto robot_name = rpc_cli->getRobotNames().front();
  // 接口调用: 获取当前的关节角
  std::vector<double> q = rpc_cli->getRobotInterface(robot_name)
                              ->getRobotState()
                              ->getJointPositions();
  printVec(q, "joint positions: ");
  // 接口调用: 获取当前的关节角
  std::vector<double> tp = rpc_cli->getRobotInterface(robot_name)
                              ->getRobotState()
                              ->getTcpPose();
  printVec(tp, "tcp pose: ");
  if (run_calculations) {
    // 保留显式传入变换参数时的计算行为。
    exampleCoordinateTransform(rpc_cli, pose_base_B, pose_base_C);
    exampleGetPoseBeforeTransform(rpc_cli, pose_after, transform, tcp_offset);
  }

  // 接口调用: 退出登录
  rpc_cli->logout();
  // 接口调用: 断开连接
  rpc_cli->disconnect();

  return 0;
}
