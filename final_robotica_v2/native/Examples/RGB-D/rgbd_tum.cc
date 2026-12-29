/**
 * @file rgbd_tum.cc
 * @author guoqing (1337841346@qq.com)
 * @brief TUM RGBD 数据集上测试ORB-SLAM2
 * @version 0.1
 * @date 2019-02-16
 * 
 * @copyright Copyright (c) 2019
 * 
 */


/**
* This file is part of ORB-SLAM2.
*
* Copyright (C) 2014-2016 Raúl Mur-Artal <raulmur at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/raulmur/ORB_SLAM2>
*
* ORB-SLAM2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with ORB-SLAM2. If not, see <http://www.gnu.org/licenses/>.
*/



#include<iostream>
#include<algorithm>
#include<fstream>
#include<sstream>
#include<cstring>
#include<chrono>
#include<cmath>
#include<limits>
#include<sys/prctl.h>
#include<sys/syscall.h>
#include<linux/capability.h>
#include<unistd.h>
#include<opencv2/core/core.hpp>

#include <memory>//zt1

#include<System.h>
#include<Optimizer.h>

#include "Frame.h"//zt2 
#include "SemanticConfig.h"
#include "ExperimentTiming.h"
#include "OfflineOutputGuard.h"
#include "OfflinePilotRootPolicy.h"
#include "RgbdInputLifecycle.h"

//for socket//zt4
#include <sys/types.h>
#include <sys/time.h>
#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <errno.h>

using namespace std;
extern char **environ;

static string JoinDatasetPath(const string &datasetPath, const string &imagePath)
{
    if(!imagePath.empty() && imagePath[0] == '/')
        return imagePath;

    return datasetPath + "/" + imagePath;
}

/**
 * @brief 加载图像
 * 
 * @param[in] strAssociationFilename    关联文件的访问路径
 * @param[out] vstrImageFilenamesRGB     彩色图像路径序列
 * @param[out] vstrImageFilenamesD       深度图像路径序列
 * @param[out] vTimestamps               时间戳
 */
bool LoadImages(const string &strAssociationFilename, vector<string> &vstrImageFilenamesRGB,
                vector<string> &vstrImageFilenamesD, vector<double> &vTimestamps);
int main(int argc, char **argv)
{
    // exec resets dumpability. Re-establish and check protection in this
    // executable before any configuration, dataset or output access.
    // This does not claim protection for the loader-to-main exec window.
    struct __user_cap_header_struct cap_header = {};
    struct __user_cap_data_struct caps[2] = {};
    cap_header.version = _LINUX_CAPABILITY_VERSION_3;
    const int supplementary_groups = getgroups(0, nullptr);
    if(getuid()!=998 || geteuid()!=998 || getgid()!=998 || getegid()!=998 ||
       supplementary_groups!=0 ||
       syscall(SYS_capget,&cap_header,caps)!=0 ||
       caps[0].effective || caps[0].permitted || caps[0].inheritable ||
       caps[1].effective || caps[1].permitted || caps[1].inheritable ||
       prctl(PR_SET_NO_NEW_PRIVS,1,0,0,0)!=0 ||
       prctl(PR_SET_DUMPABLE,0,0,0,0)!=0 ||
       prctl(PR_GET_DUMPABLE,0,0,0,0)!=0 ||
       prctl(PR_GET_NO_NEW_PRIVS,0,0,0,0)!=1)
    {
        cerr << "[RuntimeProtection] rejected identity/capabilities/protection" << endl;
        return 2;
    }
    cerr << "[RuntimeProtection] uid=998 gid=998 groups=0 caps=0 dumpable=0 nnp=1" << endl;
    // Printed before argument validation so build/profile capability can be
    // verified without starting Tracking or the semantic IPC client.
    cout << "[BuildCapability] ACTIVE_MODE="
         << ENABLE_OBJECT_DYNAMIC_ACTIVE_MODE
         << " SHADOW_MODE=" << ENABLE_OBJECT_DYNAMIC_SHADOW_MODE
         << " REALIZED_WORK_COUNTERS=" << ORB_SLAM2_REALIZED_WORK_COUNTERS
         << endl;

    if(argc != 5)
    {
        cerr << endl << "Usage: ./rgbd_tum path_to_vocabulary path_to_settings path_to_sequence path_to_association" << endl;
        return 1;
    }

    // Author-approved P03: B10 OFF/COUNT_ONLY; B5 COUNT_ONLY only.
    // The same binary handles OFF and COUNT_ONLY; no semantic IPC is permitted.
    // Reject every other ORB_SLAM2_* control before the library can inspect it.
    // A separate launcher must also clear LD_*, ROS_* and plugin variables
    // before the dynamic loader starts; checking those here would be too late.
    const char* allowed_keys[]={"ORB_SLAM2_SEMANTIC_MODE","ORB_SLAM2_OBJECT_MAP",
        "ORB_SLAM2_POSE_BUDGET_MODE","ORB_SLAM2_REALIZED_WORK_MODE",
        "ORB_SLAM2_OUTPUT_DIR"};
    for(char **env=environ; env && *env; ++env)
    {
        if(std::strncmp(*env,"ORB_SLAM2_",10)!=0) continue;
        const char* equals=std::strchr(*env,'=');
        const std::string key(*env,equals?equals-*env:std::strlen(*env));
        bool allowed=false;
        for(const char* candidate:allowed_keys)
            if(key==candidate) allowed=true;
        if(!allowed){cerr << "[OfflinePilot] unexpected ORB_SLAM2 control: "
                         << key << endl;return 2;}
    }
    const char* semantic_mode = getenv("ORB_SLAM2_SEMANTIC_MODE");
    const char* object_map = getenv("ORB_SLAM2_OBJECT_MAP");
    const char* budget_mode = getenv("ORB_SLAM2_POSE_BUDGET_MODE");
    const char* work_mode = getenv("ORB_SLAM2_REALIZED_WORK_MODE");
    const bool count_only = work_mode && strcmp(work_mode,"COUNT_ONLY")==0;
    const bool off = work_mode && strcmp(work_mode,"OFF")==0;
    const bool b10 = budget_mode && strcmp(budget_mode,"B10")==0;
    const bool b5 = budget_mode && strcmp(budget_mode,"B5")==0;
    const bool approved_budget_mode = (b10 && (count_only || off))
        || (b5 && count_only);
    if(!semantic_mode || strcmp(semantic_mode,"0")!=0 ||
       !object_map || strcmp(object_map,"0")!=0 ||
       !approved_budget_mode || getenv("ORB_SLAM2_SOCKET_PATH") ||
       getenv("ORB_SLAM2_REALIZED_WORK_LOG") ||
       getenv("ORB_SLAM2_REALIZED_WORK_LOG_MODE") ||
       getenv("ORB_SLAM2_POSE_BUDGET_LOG") ||
       getenv("ORB_SLAM2_POSE_ITERATION_LOG") ||
       getenv("ORB_SLAM2_OBSERVATION_IDENTITY_LOG") ||
       getenv("ORB_SLAM2_OPTIMIZER_MEASUREMENT_LOG") ||
       getenv("ORB_SLAM2_V5_D3_ONLINE_LOG"))
    {
        cerr << "[OfflinePilot] explicit offline B10/OFF-or-COUNT_ONLY or B5/COUNT_ONLY required" << endl;
        return 2;
    }
    // Bind this isolated candidate to a new, dedicated experiment workspace.
    // The caller must explicitly provide the matching root; historical phase
    // directories are never accepted as output destinations.
    const char* requested_root = getenv("BSRW_PILOT_OUTPUT_ROOT");
    const char* requested_output = getenv("ORB_SLAM2_OUTPUT_DIR");
    OfflineOutputGuard output_guard;
    std::string out_dir, output_error;
    if(!BSRWOfflinePilot::RootApproved(requested_root))
    {
        cerr << "[OfflinePilot] output root is missing or outside approved isolated workspace" << endl;
        return 2;
    }
    if(!requested_output ||
       !output_guard.Prepare(requested_root,requested_output,out_dir,output_error))
    {
        cerr << "[OfflinePilot] output rejected: " << output_error << endl;
        return 2;
    }
    ORB_SLAM2::Optimizer::BindOfflineOutputGuard(
        &output_guard,out_dir+"/realized_work.csv");
    if(count_only && setenv("ORB_SLAM2_REALIZED_WORK_LOG",
                            (out_dir+"/realized_work.csv").c_str(),1)!=0)
    {
        cerr << "[OfflinePilot] cannot bind work log to output directory" << endl;
        return 2;
    }

  //zt6********
    const bool use_semantics = ORB_SLAM2::SemanticConfig::UseSemanticPipeline();
    if(use_semantics || ORB_SLAM2::SemanticConfig::UseObjectSemanticMap())
    {
        cerr << "[OfflinePilot] semantic features are not permitted" << endl;
        return 2;
    }
    // Retrieve paths to images
    //按顺序存放需要读取的彩色图像、深度图像的路径，以及对应的时间戳的变量
    vector<string> vstrImageFilenamesRGB;
    vector<string> vstrImageFilenamesD;
    vector<double> vTimestamps;
    //从命令行输入参数中得到关联文件的路径
    string strAssociationFilename = string(argv[4]);
    //从关联文件中加载这些信息
    
strAssociationFilename = argv[4];      // 使用你传入的绝对路径 associations_abs.txt
cout << "Using association file: " << strAssociationFilename << endl;  // 输出调试信息，确认文件路径
cout << "Dataset folder: " << argv[3] << endl;    // 输出 dataset 文件夹，确认 argv[3] 是否正确


if(!LoadImages(strAssociationFilename, vstrImageFilenamesRGB, vstrImageFilenamesD, vTimestamps)) return 2;

    // Check consistency in the number of images and depthmaps
    //彩色图像和深度图像数据的一致性检查
    int nImages = vstrImageFilenamesRGB.size();
    std::vector<int> commonTrackingStates(nImages,-999); // NOT_SUBMITTED until returned.
    auto writeTrackingStates = [&](const char* name) {
        std::ostringstream states;
        states.precision(17);
        states << "frame_index,input_timestamp,tracking_state\n";
        for(int frame=0;frame<nImages;++frame)
            states << frame << ',' << vTimestamps[frame] << ','
                   << commonTrackingStates[frame] << '\n';
        std::string error;
        const bool ok=output_guard.WriteExclusive(name,states.str(),error);
        if(!ok) cerr << "[OfflinePilot] tracking state record failed: " << error << endl;
        return ok;
    };
    if(vstrImageFilenamesRGB.empty())
    {
        cerr << endl << "No images found in provided path." << endl;
        return 1;
    }
    else if(vstrImageFilenamesD.size()!=vstrImageFilenamesRGB.size())
    {
        cerr << endl << "Different number of images for rgb and depth." << endl;
        return 1;
    }

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    //初始化ORB-SLAM2系统
    try {
    ORB_SLAM2::System SLAM(argv[1],argv[2],ORB_SLAM2::System::RGBD,false);
    BSRWOfflinePilot::ShutdownThenFlush<ORB_SLAM2::System> lifecycle(
        SLAM, &ORB_SLAM2::Optimizer::FlushRealizedWorkLog);

    // Vector for tracking time statistics
    vector<float> vTimesTrack;
    vTimesTrack.resize(nImages);

    cout << endl << "-------" << endl;
    cout << "Start processing sequence ..." << endl;
    cout << "Images in the sequence: " << nImages << endl << endl;

    // Main loop
    cv::Mat imRGB, imD;
    vector<std::pair<vector<double>, int>> detect_result,detect_result_test2;
    ORB_SLAM2::ExperimentTiming::Reset(nImages, 30);
    //对图像序列中的每张图像展开遍历
    // Object obj;
    
    for(int ni=0; ni<nImages; ni++)
    {
        ORB_SLAM2::ExperimentTiming::SetCurrentFrame(ni);
        const std::chrono::steady_clock::time_point end_to_end_start =
            std::chrono::steady_clock::now();
        //****
        // string strPathToDetectionResult = argv[5] + std::to_string(vTimestamps[ni]) + ".txt";//读取detect_result
        // LoadBoundingBox(strPathToDetectionResult, detect_result);
        // if (detect_result.empty()){
        //     cerr << endl << "LoadBoundingBox is wrong !" << endl;
        //     return 1;
        // }
        //*****
        
        //! 读取图像
        // Read image and depthmap from file
        const string rgbPath = JoinDatasetPath(string(argv[3]), vstrImageFilenamesRGB[ni]);
        const string depthPath = JoinDatasetPath(string(argv[3]), vstrImageFilenamesD[ni]);
        BSRWOfflinePilot::ReadRgbdPair(rgbPath,depthPath,imRGB,imD);
        double tframe = vTimestamps[ni];


#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
#else
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
#endif

    //zt7*****
        // Pass the image to the SLAM system
        //! 追踪
        if(ni % 25 == 0)
            cout << "[RGBD_TUM] frame " << ni << "/" << nImages << endl;
        detect_result.clear(); // Semantic IPC is absent in this build.
        // sleep(0.5);
        {
            ORB_SLAM2::ScopedExperimentTimer tracking_timing(
                ORB_SLAM2::TimingComponent::TrackingTotal);
            SLAM.TrackRGBD(imRGB,imD,tframe,detect_result);
        }
        // Observe after the TrackRGBD-only timer; EndToEndFrame still includes this cost.
        commonTrackingStates[ni]=SLAM.GetTrackingState();
        // ✅ 保存过滤后的彩色图像 + 特征点 + 检测框（第100帧）zt为了保存图片加入
        if (ni == 100)
        {
            cv::Mat img = imRGB.clone();

            ORB_SLAM2::Frame currentFrame = SLAM.GetTrackingFrame();  // 获取当前帧（需在 System 中添加该函数）

            // 画静态特征点
            for (size_t i = 0; i < currentFrame.mvKeys.size(); ++i)
            {
                const cv::KeyPoint& kp = currentFrame.mvKeys[i];
                if (kp.pt.x > 0 && kp.pt.y > 0)  // 被剔除的点坐标为 -100
                    cv::circle(img, kp.pt, 2, cv::Scalar(0, 255, 0), -1);  // 绿色特征点
            }

            // 画人类目标的检测框
            for (const auto& det : detect_result)
            {
                const vector<double>& bbox = det.first;
                int class_id = det.second;

                if (bbox.size() >= 4 && ORB_SLAM2::SemanticConfig::IsDynamicObjectClass(class_id))
                {
                    int left = static_cast<int>(bbox[0]);
                    int top = static_cast<int>(bbox[1]);
                    int right = static_cast<int>(bbox[2]);
                    int bottom = static_cast<int>(bbox[3]);

                    cv::rectangle(img, cv::Rect(left, top, right - left, bottom - top),
                                  cv::Scalar(255, 0, 0), 2);  // 蓝色边框
                }
            }

            // 保存图像
            std::vector<unsigned char> encoded;
            if(!cv::imencode(".png",img,encoded) ||
               !output_guard.WriteExclusive("Frame_YDOF_filtered.png",
                   std::string(encoded.begin(),encoded.end()),output_error))
            {
                throw std::runtime_error("GUARDED_IMAGE_OUTPUT_FAILED: " + output_error);
            }
        }//zt为了保存图片加入
        detect_result.clear();
    //zt7*****  
#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
#else
        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
#endif

        //! 计算耗时
        double ttrack= std::chrono::duration_cast<std::chrono::duration<double> >(t2 - t1).count();
        ORB_SLAM2::ExperimentTiming::Add(
            ORB_SLAM2::TimingComponent::EndToEndFrame,
            std::chrono::duration_cast<std::chrono::duration<double> >(
                t2 - end_to_end_start).count());

        vTimesTrack[ni]=ttrack;

        //! 根据时间戳,准备加载下一张图片
        // Wait to load the next frame
        double T=0;
        if(ni<nImages-1)
            T = vTimestamps[ni+1]-tframe;
        else if(ni>0)
            T = tframe-vTimestamps[ni-1];

        if(ttrack<T)
            usleep((T-ttrack)*1e6);
    }

    // Native thread shutdown precedes the first COUNT_ONLY serialization.
    lifecycle.Finish();

    // Tracking time statistics
    //统计分析追踪耗时
    sort(vTimesTrack.begin(),vTimesTrack.end());
    float totaltime = 0;
    for(int ni=0; ni<nImages; ni++)
    {
        totaltime+=vTimesTrack[ni];
    }
    cout << "-------" << endl << endl;
    cout << "median tracking time: " << vTimesTrack[nImages/2] << endl;
    cout << "mean tracking time: " << totaltime/nImages << endl;

    // Save camera trajectory
    //保存最终的相机轨迹
    //SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");
    std::ostringstream frame_report,summary_report,camera_traj,keyframe_traj;
    const bool reports_ok=ORB_SLAM2::ExperimentTiming::WriteReports(
        frame_report,summary_report);
    SLAM.SaveTrajectoryTUM(camera_traj);
    SLAM.SaveKeyFrameTrajectoryTUM(keyframe_traj);
    if(!camera_traj.good() || !keyframe_traj.good() ||
       camera_traj.str().empty() || keyframe_traj.str().empty())
        throw std::runtime_error("NO_VALID_TRAJECTORY_OUTPUT");
    std::string output_write_error;
    const bool output_ok=reports_ok && camera_traj.good() && keyframe_traj.good()
        && writeTrackingStates("tracking_status.csv")
        && output_guard.WriteExclusive("runtime_breakdown.csv",frame_report.str(),output_write_error)
        && output_guard.WriteExclusive("runtime_summary.csv",summary_report.str(),output_write_error)
        && output_guard.WriteExclusive("CameraTrajectory.txt",camera_traj.str(),output_write_error)
        && output_guard.WriteExclusive("KeyFrameTrajectory.txt",keyframe_traj.str(),output_write_error);
    if(!output_ok) cerr << "[OfflinePilot] guarded output failed: " << output_write_error << endl;

    if(!output_ok || !output_guard.RegularNonempty("CameraTrajectory.txt") ||
       !output_guard.RegularNonempty("KeyFrameTrajectory.txt"))
    {
        cerr << "[OfflinePilot] required trajectory or timing output missing" << endl;
        return 2;
    }
    if(count_only)
    {
        std::string status_text,read_error;
        const bool status_ok=output_guard.ReadSmallFile(
            "realized_work.csv.status.csv",status_text,read_error);
        std::istringstream status(status_text);
        std::string header, row;
        if(!output_guard.RegularNonempty("realized_work.csv") ||
           !output_guard.RegularNonempty("realized_work.csv.rounds.csv") ||
           !status_ok || !std::getline(status,header) || !std::getline(status,row) ||
           row!="REALIZED_LM_WORK_STATUS_V2,COUNT_ONLY,1,0,0,0")
        {
            cerr << "[OfflinePilot] COUNT_ONLY work log incomplete" << endl;
            return 2;
        }
    }

    return 0;
    } catch (const std::exception& error) {
        writeTrackingStates("tracking_status_failed.csv");
        cerr << "[OfflinePilot] RUN_FAILED: " << error.what() << endl;
        std::string log_error;
        if(!output_guard.WriteExclusive("run_failure.txt",
              std::string("RUN_FAILED\n")+error.what()+"\n",log_error))
            cerr << "[OfflinePilot] failure record write failed: " << log_error << endl;
        return 3;
    } catch (...) {
        writeTrackingStates("tracking_status_failed.csv");
        cerr << "[OfflinePilot] RUN_FAILED: unknown exception" << endl;
        std::string log_error;
        if(!output_guard.WriteExclusive("run_failure.txt","RUN_FAILED\nunknown exception\n",log_error))
            cerr << "[OfflinePilot] failure record write failed: " << log_error << endl;
        return 3;
    }
}

//从关联文件中提取这些需要加载的图像的路径和时间戳
bool LoadImages(const string &strAssociationFilename, vector<string> &vstrImageFilenamesRGB,
                vector<string> &vstrImageFilenamesD, vector<double> &vTimestamps)
{
    ifstream input(strAssociationFilename);
    if(!input) { cerr << "[OfflinePilot] association cannot be opened" << endl; return false; }
    string line;
    size_t line_number=0;
    double previous=-std::numeric_limits<double>::infinity();
    while(std::getline(input,line))
    {
        ++line_number;
        const size_t first=line.find_first_not_of(" \t\r");
        if(first==string::npos || line[first]=='#') continue;
        std::istringstream row(line);
        double rgb_time=0, depth_time=0;
        string rgb,depth,extra;
        if(!(row>>rgb_time>>rgb>>depth_time>>depth) || (row>>extra) ||
           !std::isfinite(rgb_time) || !std::isfinite(depth_time) ||
           rgb_time<=previous)
        {
            cerr << "[OfflinePilot] malformed/nonmonotonic association row " << line_number << endl;
            return false;
        }
        previous=rgb_time;
        vTimestamps.push_back(rgb_time);
        vstrImageFilenamesRGB.push_back(rgb);
        vstrImageFilenamesD.push_back(depth);
    }
    if(input.bad()) { cerr << "[OfflinePilot] association read failure" << endl; return false; }
    return true;
}
