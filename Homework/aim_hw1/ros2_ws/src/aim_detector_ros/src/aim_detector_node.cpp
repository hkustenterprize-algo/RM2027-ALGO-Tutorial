#include <cstdio>
#include<aim_detector_ros/aim_detector_node.hpp>
namespace RM2027
{
  AimDetectorNode::AimDetectorNode([[maybe_unused]] int argc, [[maybe_unused]] char ** argv):Node("AimDetectorNode")
  {
    show_gui_=true;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--no-gui") show_gui_ = false;
    }
    model_path_= "../../Lecture/Aim_L1/2_hello_detector/assets/yolov5.xml";
    camera_yaml_= "config/camera.yaml";

    cv::FileStorage fs(camera_yaml_, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        std::cerr << "[ERROR] 无法打开相机配置文件：" << camera_yaml_
                  << "（请在 Homework/aim_hw1/ 目录下运行）\n";
    }
    int width,height;
    width=height=1;
    fs["camera_matrix"] >> K_;
    fs["distortion_coefficients"] >> D_;
    fs["image_width"] >> width;
    fs["image_height"] >> height;
    fs.release();

    const cv::Size frame_size(width,height);
    cv::initUndistortRectifyMap(K_,D_,cv::Mat(),K_,frame_size,CV_16SC2,map1_,map2_);

    detector_=std::make_unique<YoloDetector>(model_path_, 0.75f, 0.45f, "CPU");

    sub_im_=create_subscription<sensor_msgs::msg::Image>("/image_raw",rclcpp::SensorDataQoS(),
    std::bind(&AimDetectorNode::process_image,this,std::placeholders::_1));
    pub_=create_publisher<sensor_msgs::msg::Image>("/detector/debug_image",10);
  }
  LocalLightbar AimDetectorNode::extractLightbarFromRect(const cv::RotatedRect& rr, const cv::Point2f& offset)
  {
    cv::Point2f v[4];
    rr.points(v);
    float d01 = static_cast<float>(cv::norm(v[0] - v[1]));
    float d12 = static_cast<float>(cv::norm(v[1] - v[2]));

    cv::Point2f p_a, p_b;
    float length = 0.0f, width = 0.0f;
    if (d01 < d12) {
        p_a = 0.5f * (v[0] + v[1]);
        p_b = 0.5f * (v[2] + v[3]);
        width = d01;
        length = d12;
    } else {
        p_a = 0.5f * (v[1] + v[2]);
        p_b = 0.5f * (v[3] + v[0]);
        width = d12;
        length = d01;
    }
    if (p_a.y > p_b.y) std::swap(p_a, p_b);

    LocalLightbar lb;
    lb.top = p_a + offset;
    lb.bottom = p_b + offset;
    lb.center = 0.5f * (lb.top + lb.bottom);
    lb.length = length;
    lb.width = width;
    return lb;
  }
  cv::Rect AimDetectorNode::computeSafeRoi(const ArmorDetection& det, const cv::Size& frame_size)
  {
    auto box=cv::boundingRect(std::vector<cv::Point2f>(det.points.begin(),det.points.end()));
    int pad_x=std::max(12,int(0.35*box.width));
    int pad_y=std::max(12,int(0.45*box.height));
    cv::Rect exbox(box.x-pad_x,box.y-pad_y,box.width+2*pad_x,box.height+2*pad_y);
    return exbox&cv::Rect(0,0,frame_size.width,frame_size.height);
  }
  RefinedArmor AimDetectorNode::refineArmorInRoi(const cv::Mat& undist_frame, const ArmorDetection& det)
  {
    RefinedArmor out;
    out.raw = det;
    out.refined = det.points;
    out.roi_rect = computeSafeRoi(det, undist_frame.size());
    out.is_refined = false;
    out.mean_shift_px = 0.0f;

    // 在此补全 ROI 内传统灯条端点精修与失败兜底逻辑...
    if(out.roi_rect.empty())return out;
    cv::Mat roi=undist_frame(out.roi_rect).clone();
    cv::Mat gray;
    cv::cvtColor(roi,gray,cv::COLOR_BGR2GRAY);
    double max_val=0.0;cv::minMaxLoc(gray,nullptr,&max_val);
    double thresh=std::max(110.0,max_val*0.68);
    cv::Mat bin;
    cv::threshold(gray,bin,thresh,255,cv::THRESH_BINARY);
    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(bin,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
    std::vector<LocalLightbar> lbs;
    for(auto xx:contours)
    {
        if(cv::contourArea(xx)<12)continue;
        cv::RotatedRect rect=cv::minAreaRect(xx);
        auto lb=extractLightbarFromRect(rect,out.roi_rect.tl());
        if(lb.width/lb.length>=0.75||lb.length<4)continue;
        lbs.push_back(lb);
    }
    cv::Point2f L_mid=0.5*(det.points[0]+det.points[3]);
    cv::Point2f R_mid=0.5*(det.points[1]+det.points[2]);
    const double mx_dis=std::max(14.0,0.35*det.box.width);
    LocalLightbar best_L,best_R;
    double min_sum=std::numeric_limits<double>::max();
    bool flag=0;
    for(size_t i=0;i<lbs.size();i++)
    {
        auto llb=lbs[i];
        double ld=cv::norm(llb.center-L_mid);
        if(ld>mx_dis)continue;
        for(size_t j=0;j<lbs.size();j++)
        {
            auto rlb=lbs[j];
            if(i==j)continue;
            double rd=cv::norm(rlb.center-R_mid);
            if(rd>mx_dis)continue;
            if(llb.center.x>=rlb.center.x)continue;
            if(ld+rd<min_sum){flag=1;min_sum=ld+rd; best_L=llb;best_R=rlb;}
        }
    }
    if(flag)
    {

        // static int dbg = 0;
        // if (dbg < 5) {
        //     ++dbg;
        //     std::cout << "[DBG] n_lbs=" << lbs.size()
        //               << " det0=" << det.points[0] << " det1=" << det.points[1]
        //               << " det2=" << det.points[2] << " det3=" << det.points[3]
        //               << "\n      L_mid=" << L_mid << " R_mid=" << R_mid
        //               << " max_dis=" << mx_dis
        //               << "\n      best_L: top=" << best_L.top << " bot=" << best_L.bottom
        //               << " len=" << best_L.length << " wid=" << best_L.width
        //               << "\n      best_R: top=" << best_R.top << " bot=" << best_R.bottom
        //               << " len=" << best_R.length << " wid=" << best_R.width
        //               << std::endl;
        // }
        

        out.refined={best_L.top,best_R.top,best_R.bottom,best_L.bottom};
        out.is_refined=true;
        out.mean_shift_px=0;
        for(int i=0;i<4;i++)
            out.mean_shift_px+=cv::norm(det.points[i]-out.refined[i]);
        out.mean_shift_px/=4.0;
    }
    // (void)extractLightbarFromRect;
    return out;
  }
  void AimDetectorNode::drawComparisonAndZoom(cv::Mat& canvas, const cv::Mat& clean_undist,const std::vector<RefinedArmor>& armors)
  {
    (void) clean_undist;
    const RefinedArmor *best=nullptr;
    for (const auto& r : armors) {
        for (int i = 0; i < 4; ++i) {
            cv::line(canvas, r.raw.points[i], r.raw.points[(i + 1) % 4], {0, 220, 255}, 1);
        }
        if(!r.is_refined)continue;
        for(int i=0;i<4;i++)
        {
            cv::line(canvas,r.refined[i],r.refined[(i+1)%4],{60,255,100},2);
            cv::circle(canvas,r.refined[i],4,{60,255,100},-1);
            cv::putText(canvas,std::to_string(i),cv::Point(r.refined[i].x+4,r.refined[i].y-4),cv::FONT_HERSHEY_SIMPLEX,0.5
            ,{255,255,255},1);
        }
        if(r.roi_rect.empty())continue;
        if(best==nullptr||best->raw.confidence<r.raw.confidence)best=&r;
    }
    if(best==nullptr)return ;

    auto roi=best->roi_rect;
    auto small_im=canvas(roi).clone();

    const int tar_width=320,tar_height=240;
    const double scale=std::min((double)(tar_width)/roi.width,(double)(tar_height)/roi.height);
    
    cv::Size small_size(std::max(1.0,roi.width*scale),std::max(1.0,roi.height*scale));
    cv::Mat now_im;
    cv::resize(small_im,now_im,small_size);
    cv::Rect box(canvas.cols-now_im.cols-4,4,now_im.cols,now_im.rows);
    now_im.copyTo(canvas(box));
    cv::rectangle(canvas,cv::Rect(box.x-1,box.y-1,box.width,box.height),{255,255,255});
  }
  void AimDetectorNode::process_image(const sensor_msgs::msg::Image& msg)
  {
    cv::Mat raw,undist;
    raw=cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::BGR8)->image;

    cv::remap(raw,undist,map1_,map2_,cv::INTER_LINEAR);

    auto detections = detector_->detect(undist);
    std::vector<RefinedArmor> results;
    results.reserve(detections.size());
    for (const auto& det : detections) {
        RefinedArmor r = refineArmorInRoi(undist, det);
        results.push_back(r);
    }

    cv::Mat vis = undist.clone();
    drawComparisonAndZoom(vis, undist, results);

    cv_bridge::CvImage out;
    out.header=msg.header;
    out.encoding=sensor_msgs::image_encodings::BGR8;
    out.image=vis;
    pub_->publish(*out.toImageMsg());

    if (show_gui_) {
        cv::imshow("Aim HW1 Part 2 - YOLO (Yellow) vs ROI Refined (Green)", vis);
        int key = cv::waitKey(1);
        if (key == 27 || key == 'q') rclcpp::shutdown();
    }
  }
}
int main([[maybe_unused]] int argc, [[maybe_unused]] char ** argv)
{
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<RM2027::AimDetectorNode>(argc,argv));
  rclcpp::shutdown();
  return 0;
}
/*
# 终端1：海康相机（先确认 lsusb 有 2bdf:0001）
cd /mnt/d/RM/RM2027-ALGO-Tutorial/Homework/aim_hw1/ros2_ws
source /opt/ros/lyrical/setup.bash && source install/setup.bash
ros2 launch hik_camera camera.launch.py

# 终端2：你的节点（在 aim_hw1 目录下跑，相对路径才找得到 config/model）
cd /mnt/d/RM/RM2027-ALGO-Tutorial/Homework/aim_hw1
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
ros2 run aim_detector_ros aim_detector_node
*/
/*
cd /mnt/d/RM/RM2027-ALGO-Tutorial/Homework/aim_hw1/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select aim_detector_ros
source install/setup.bash

# 终端 A
ros2 topic hz /image_raw

# 终端 B
ros2 topic hz /detector/debug_image

*/