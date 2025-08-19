#include "ros/ros.h"
#include <hk_cam/hk_cam.h>
#include <sensor_msgs/image_encodings.h>
#include <sstream>
#include <std_srvs/Empty.h>
#include <iostream>

int main(int argc, char **argv)
{
	std::string camera_name;
	float camera_rate=0.0;
	hk_cam::HKCam cam_;
	sensor_msgs::Image 			image_msg;
	sensor_msgs::CameraInfo 	cam_msg;
	ros::init(argc, argv, "hk_cam");
	ros::NodeHandle hikrobot_camera;
	ros::NodeHandle hikrobot_camera_priv("~");
	image_transport::Publisher image_pub;
	image_transport::ImageTransport it(hikrobot_camera); 
	cam_.Cam_info(hikrobot_camera,hikrobot_camera_priv);//load	config from yaml
	if(!cam_.Cam_init())
	{
		ROS_ERROR("Camera init failed,Check camera parameters from yaml file!");
		return false;
	}
	camera_name=cam_.Cam_GetID();	
	image_transport::CameraPublisher pub = it.advertiseCamera("/"+camera_name+"/image_raw", 1000); 
	//topic????
	//-------------------10hz-----------------//
	camera_rate=cam_.Cam_FrameRate();
	ros::Rate rate((int)camera_rate);
	ROS_INFO("Start to Grab,Refresh:%d!",(int)camera_rate);
	while (ros::ok())
	{
		if(!cam_.GrabImage(&image_msg,&cam_msg))
		{
			continue;
		}
		pub.publish(image_msg, cam_msg); 
		rate.sleep();
		ros::spinOnce();
	}
	return true;
}