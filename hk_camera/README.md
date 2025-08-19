#### 海康机器人工业摄像头驱动
该Demo是基于ROS1进行开发的海康工业摄像头调用驱动，并实时输出发布的ROS图像消息topic
支持mono8、BGR等输出，如果需要支持格式，请自行修改bool GrabImage(sensor_msgs::Image* msg,sensor_msgs::CameraInfo *cam_msg);
### SDK安装
在海康工业相机官网下载SDK，注意需要根据不同的系统下载对应的SDK版本安装。
网址：https://www.hikrobotics.com/cn/machinevision/service/download?module=0

### 使用
```
mkdir -p ~/hkcam_ws/src
unzip hk_cam.zip
cp hk_cam ~/hkcam_ws/src -rf
cd ~/hkcam_ws
catkin_make #编译
#相机参数配置
gedit src/hk_cam/config/camera_0.yaml
#修改对应参数，例如：
DeviceUserID: camera_0			#自定义相机名称，用于多相机区分
DeviceSerialNumber: 'L40487110'	#跟进相机机身标签修改			
CamType: 0          			#黑白or彩色相机，mono 0 和 Color 1
#其他参数请自行修改设置，demo中未完全实现

#如需多相机，请依次修改、新增yaml文件，并新增launch文件(src/hk_cam/launch)
gedit src/hk_cam/config/camera_0.yaml
gedit src/hk_cam/config/camera_1.yaml
gedit src/hk_cam/config/camera_2.yaml
....
#run---------
#单相机
source devel/setup.bash
roslaunch hk_cam hk_cam_camera_0.launch

#多相机
source devel/setup.bash
roslaunch hk_cam hk_cam_camera_all.launch
```
