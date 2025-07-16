#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/opencv.hpp>

class SemanticProcessor
{
private:
    ros::Publisher label_pub_;
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;

public:
    SemanticProcessor() : nh_("~"), it_(nh_)
{
        label_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/semantic_labels", 1);
        image_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &SemanticProcessor::imageCallback, this);
        ROS_INFO("Semantic camera node initialized.");
    }

    void imageCallback(const sensor_msgs::ImageConstPtr &msg)
{
    try
    {
        cv::Mat sem_image = cv_bridge::toCvShare(msg, "bgr8")->image;
        processSemanticImage(sem_image, msg->header);
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
    }
}

    void processSemanticImage(const cv::Mat &image, const std_msgs::Header &header)
{
    cv::Mat label_img(image.rows, image.cols, CV_8UC1, cv::Scalar(255));  // 255 = unknown

    for (int i = 0; i < image.rows; ++i) {
      for (int j = 0; j < image.cols; ++j) {
        cv::Vec3b pixel = image.at<cv::Vec3b>(i, j);

        if (pixel == cv::Vec3b(128 , 128 , 128)) // grey=0=road
            label_img.at<uchar>(i, j) = 0;
        else if (pixel == cv::Vec3b(0, 0, 255)) // red=1=cars
            label_img.at<uchar>(i, j) = 1;
        else if (pixel == cv::Vec3b(4, 235, 255)) //yellow=2=traffic light
            label_img.at<uchar>(i, j) = 2;
        else if (pixel == cv::Vec3b(0 , 0, 0))  //black=not drivable=3
            label_img.at<uchar>(i, j) = 3;
        else
            label_img.at<uchar>(i, j) = 255;
    }
   };
    sensor_msgs::ImagePtr label_msg = cv_bridge::CvImage(header, "mono8", label_img).toImageMsg();
        label_pub_.publish(label_msg);


}
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "semantic_processor_node");
    SemanticProcessor sp;
    ros::spin();
    return 0;
}



