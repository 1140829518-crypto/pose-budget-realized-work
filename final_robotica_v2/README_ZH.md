# BSRW最终Robotica V2代码

本目录对应《Realized Workload Evaluation and Stopping-State-Aware Budget Response Analysis for RGB-D SLAM Pose Optimization》，作者Jianing Dong、Chunyan Wang。完整命令见[英文说明](README.md)。

已有仓库早期V1分析材料、提交历史及旧代码分支全部保留，本目录单独登记最终V2计数与停止状态分析。native为实际原生生产源代码和g2o/DBoW2依赖；capture为真实固定问题采集与严格重放；replay含预算响应、共同目标及边界工具；analysis含工作量、停止共现/平台、离线对照/信息消融、成本解释、WAIT28、自然波动及图表脚本。SOURCE_IDENTITIES.csv记录原始身份及路径移植。

独立Linux环境安装C++14、OpenCV4.2、Eigen3.3、Pangolin、CMake和图形依赖，执行`cmake -S native -B build`及`cmake --build build -j2`仅构建，不自动求解。在线驱动保留原安全合同：uid/gid998、无附加组和能力、固定/var/lib/bsrw/runs新输出、不可转储及no-new-privileges。不能为了便于运行而静默删掉这些保护；本仓库不自动改用户或虚拟机。

原始RGB-D/GT/词典、固定快照及私有日志不公开打包。数据从原维护方取得；支持记录按论文声明向通讯作者合理请求。重放脚本对给定快照运行B1/B3/B5/B10，保留失败，不挑选重跑。分析脚本要求原有证据目录布局，必要时通过BSRW_EVIDENCE_ROOT及两个返回目录环境变量指定；缺失数据不能补造。

保留24+16固定问题、160预算单元、144机制重放、31508轮和7877调用的不同统计单位；六次成本记录属于十二次正式运行的子集。WAIT28保持NOT_ESTABLISHED，自然波动和固定图一致性不能将其改成通过；预测误差降低不等于实际节时。本方法不是新LM优化器、定位改进器或已验证在线控制器。

固定Tag：bsrw-robotica-v2.0.0。新V2衍生运行时遵循GPLv3及第三方声明；旧V1文件原有MIT/CC范围不变。代码公开不代表全部实验数据公开。本次发布不运行SLAM、固定问题求解或新实验。
