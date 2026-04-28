// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include <velocity_smoother_ema/velocity_smoother_ema.hpp>
#include <iostream>
#include <atomic>
#include <string>
#include <thread>
#include <chrono>
#include <websocketpp/client.hpp>
#include <websocketpp/config/asio.hpp> 
#include <nlohmann/json.hpp>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>

using json = nlohmann::json;
using websocketpp::client;
using websocketpp::connection_hdl;

// Replace this ACCID value with your robot's actual serial number (SN)
static  std::string ACCID = "HU_D04_01_144";




const std::string ROBOT_IP = "10.192.1.2";

// WebSocket client instance
static client<websocketpp::config::asio> ws_client;

// Atomic flag for graceful exit
static std::atomic<bool> should_exit(false);

// Connection handle for sending messages
static connection_hdl current_hdl;

// Generate dynamic GUID
static std::string generate_guid()
{
    boost::uuids::random_generator gen;
    boost::uuids::uuid u = gen();
    return boost::uuids::to_string(u);
}

// Send WebSocket request with title and data
static void send_request(const std::string &title, const json &data = json::object())
{
    json message;

    // Adding necessary fields to the message
    message["accid"] = ACCID;
    message["title"] = title;
    message["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();
    message["guid"] = generate_guid();
    message["data"] = data;

    std::string message_str = message.dump();

    // Send the message through WebSocket
    ws_client.send(current_hdl, message_str, websocketpp::frame::opcode::text);
}

// Handle user commands
void handle_commands()
{
    std::cout << "Enter command ('prepare', 'loco_manip', 'movej', 'movel', 'movep', 'head', 'state', 'claw_cmd', 'claw_state', 'damping', 'zero') or 'exit' to quit:\n";
    while (!should_exit)
    {
        std::string command;
        std::cin >> command;

        if (command == "exit")
        {
            should_exit = true;
            return;
        }
        else if (command == "prepare")
        {
            send_request("request_prepare");
        }
        else if (command == "loco_manip")
        {
            int mode_value;
            std::cout << "Mode move or servo (0/1): ";
            std::cin >> mode_value;
            bool valid_input = (mode_value == 0 || mode_value == 1);
            if (!valid_input)
            {
                std::cerr << "Error: Invalid input. Please enter 0 or 1." << std::endl;
                continue;
            }

            nlohmann::json data = {{"mode", mode_value}};
            send_request("request_set_loco_manip_mode", data);
        }
        else if (command == "movej")
        {
            nlohmann::json data = {
                {"left", {-1.44532, 0.0987686, 0.179059, -1.64716, -0.0537614, 0.200834, -0.236136}},
                {"right", {0.10103, -0.0987769, -0.179462, -1.64705, 0.0527488, 0.198867, 0.235933}},
                {"speed", 0.2}};
            send_request("request_moveJ", data);
        }
        else if (command == "movel")
        {
            nlohmann::json data = {
                {"left_position", {0.282554, 0.282495, 0.183549}},
                {"left_pose", {0.0568807, -0.821029, -0.0970607, 0.559692}},
                {"right_position", {0.240977, -0.460845, 0.296067}},
                {"right_pose", {-0.27937, -0.677035, 0.393395, 0.555713}},
                {"speed", 0.1}};
            send_request("request_moveL", data);
        }
        else if (command == "movep")
        {
            nlohmann::json data = {
                {"left_position", {0.089644, 0.428712, 0.0519788}},
                {"left_pose", {0.269296, -0.119683, -0.489868, 0.820478}},
                {"right_position", {0.0835307, -0.531453, 0.13568}},
                {"right_pose", {-0.436152, -0.285065, 0.265969, 0.81103}},
                {"speed", 0.1}};
            send_request("request_moveP", data);
        }
        else if (command == "head")
        {
            nlohmann::json data = {
                {"head_yaw", 0.5854},
                {"head_pitch", 0.5854},
                {"speed", 0.1}};
            send_request("request_moveJ", data);
        }
        else if (command == "claw_cmd")
        {
            nlohmann::json data = {
                {"left_opening", 100},
                {"left_speed", 500},
                {"left_force", 500},
                {"left_mode", 1},
                {"right_opening", 100},
                {"right_speed", 500},
                {"right_force", 500},
                {"right_mode", 1}};
            send_request("request_set_claw_cmd", data);
        }
        else if (command == "claw_state")
        {
            send_request("request_get_claw_state");
        }
        else if (command == "state")
        {
            send_request("request_get_pose");
        }
        else if (command == "damping")
        {
            send_request("request_damping");
        }
        else if (command == "zero")
        {
            send_request("request_zero_torque");
        }

        sleep(1);

        std::cout << "\nEnter command ('prepare', 'loco_manip', 'movej', 'movel', 'movep', 'head', 'state', 'claw_cmd', 'claw_state', 'damping', 'zero') or 'exit' to quit:\n";
    }
}

// WebSocket open callback
static void on_open(connection_hdl hdl)
{
    std::cout << "Connected!" << std::endl;

    // Save connection handle for sending messages later
    current_hdl = hdl;

    // Start handling commands in a separate thread
    std::thread(handle_commands).detach();
}

// WebSocket TCP initialization handler
static void on_tcp_init(connection_hdl hdl)
{
    auto con = ws_client.get_con_from_hdl(hdl);

    // Obtain the underlying TCP socket
    auto &socket = con->get_socket().lowest_layer();

    // Configure socket options
    try
    {
        boost::system::error_code ec;

        // Set send buffer size (e.g., 2MB)
        const size_t sendBufferSize = 2 * 1024 * 1024;
        socket.set_option(websocketpp::lib::asio::socket_base::send_buffer_size(sendBufferSize), ec);

        if (ec)
        {
            printf("Failed to set send buffer size: %s", ec.message().c_str());
        }

        // Set receive buffer size (e.g., 2MB)
        const size_t recvBufferSize = 2 * 1024 * 1024;
        socket.set_option(websocketpp::lib::asio::socket_base::receive_buffer_size(recvBufferSize), ec);

        if (ec)
        {
            printf("Failed to set receive buffer size: %s", ec.message().c_str());
        }

        // Disable Nagle's algorithm to reduce latency
        socket.set_option(websocketpp::lib::asio::ip::tcp::no_delay(true), ec);

        if (ec)
        {
            printf("Failed to disable Nagle's algorithm: %s", ec.message().c_str());
        }
    }
    catch (const std::exception &e)
    {
        printf("Socket configuration exception: %s", e.what());
    }
}

// WebSocket message callback
static void on_message(connection_hdl hdl, client<websocketpp::config::asio>::message_ptr msg)
{
    // Parse JSON data from message payload
    json data = json::parse(msg->get_payload());

    // Extract 'accid' field if present
    if (data.contains("accid") && data["accid"].is_string() && ACCID.empty())
    {
        //ACCID = data["accid"].get<std::string>().c_str();
	ACCID = std::string(data["accid"].get<std::string>());
    }

    if (msg->get_payload().find("notify_robot_info") == std::string::npos)
    {
        std::cout << "Received message: " << msg->get_payload() << std::endl;
    }
}

// WebSocket close callback
static void on_close(connection_hdl hdl)
{
    std::cout << "Connection closed." << std::endl;
}

// Close WebSocket connection
static void close_connection(connection_hdl hdl)
{
    ws_client.close(hdl, websocketpp::close::status::normal, "Normal closure"); // Close connection normally
}



VelocitySmootherEma::VelocitySmootherEma(ros::NodeHandle* nh):nh_(*nh)
{
    nh_.param<double>("/alpha_v", alpha_v, 0.4);
    nh_.param<double>("/alpha_w", alpha_w, 0.4);
    nh_.param<std::string>("/raw_cmd_topic", raw_cmd_topic, "raw_cmd_vel");
    nh_.param<std::string>("/cmd_topic", cmd_topic, "cmd_vel");
    nh_.param<double>("/cmd_rate", cmd_rate, 30.0);

    velocity_sub_ = nh_.subscribe(raw_cmd_topic, 10, &VelocitySmootherEma::twist_callback, this);
    velocity_pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_topic, 10, true);
    timer = nh_.createTimer(ros::Duration(1.0 / cmd_rate), &VelocitySmootherEma::update, this);
    sdk_cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/sdk_cmd_vel", 10, true);
    //sdk_timer = nh_.createTimer(ros::Duration(0.1), &VelocitySmootherEma::sendSdkCmd, this); // 100ms定时器
    previous_x_vel = 0.0;
    previous_y_vel = 0.0;
    previous_w_vel = 0.0;
    x_vel = 0.0;
    y_vel = 0.0;
    w_vel = 0.0;
    smoothed_x_vel = 0.0;
    smoothed_y_vel = 0.0;
    smoothed_w_vel = 0.0;
}

VelocitySmootherEma::~VelocitySmootherEma()
{
    ros::shutdown();
}

void VelocitySmootherEma::sendSdkCmd(const ros::TimerEvent&)
{
    geometry_msgs::Twist sdk_cmd;
    
    // 设置固定速度：x方向0.3 m/s，z角速度0.0 rad/s
    sdk_cmd.linear.x = 0.3;
    sdk_cmd.linear.y = 0.0;
    sdk_cmd.linear.z = 0.0;
    sdk_cmd.angular.x = 0.0;
    sdk_cmd.angular.y = 0.0;
    sdk_cmd.angular.z = 0.0;
    
    // 发布到/sdk_cmd_vel话题
    sdk_cmd_pub_.publish(sdk_cmd);
    
    ROS_INFO_THROTTLE(1.0, "Publishing to /sdk_cmd_vel: linear.x = %.2f", sdk_cmd.linear.x);
}


void VelocitySmootherEma::twist_callback(const geometry_msgs::Twist::ConstPtr msg)
{
    // ROS_INFO("I RECEIVED A NEW MESSAGE");
    cmd_vel_msg_ = *msg;
    nlohmann::json data = {{"x",cmd_vel_msg_.linear.x}, {"y",0}, {"yaw", cmd_vel_msg_.angular.z}};
    send_request("request_set_walk_vel", data);
    std::cout<<"request_twist : x = "<<cmd_vel_msg_.linear.x<<" ; y = "<<   cmd_vel_msg_.linear.y<<" ; z = "<<cmd_vel_msg_.angular.z<<std::endl;

}

void VelocitySmootherEma::update(const ros::TimerEvent&)
{
    x_vel = cmd_vel_msg_.linear.x;
    y_vel = cmd_vel_msg_.linear.y;
    w_vel = cmd_vel_msg_.angular.z;

    smoothed_x_vel = alpha_v * x_vel + (1 - alpha_v) * previous_x_vel;
    smoothed_y_vel = alpha_v * y_vel + (1 - alpha_v) * previous_y_vel;
    smoothed_w_vel = alpha_w * w_vel + (1 - alpha_w) * previous_w_vel;

    cmd_vel_msg_.linear.x = smoothed_x_vel;
    cmd_vel_msg_.linear.y = smoothed_y_vel;
    cmd_vel_msg_.angular.z = smoothed_w_vel;

    previous_x_vel = smoothed_x_vel;
    previous_y_vel = smoothed_y_vel;
    previous_w_vel = smoothed_w_vel;    

    velocity_pub_.publish(cmd_vel_msg_);
    // ROS_INFO("PUBLISHING TWIST MESSAGE!");
}



//int main()
int main(int argc, char** argv)
{  
	ros::init(argc, argv, "velocity_smoother_ema");

    ros::NodeHandle nh;

    VelocitySmootherEma vse(&nh);
    ws_client.init_asio(); // Initialize ASIO for WebSocket client

    ws_client.set_access_channels(websocketpp::log::alevel::none);

    // Set WebSocket event handlers
    ws_client.set_open_handler(&on_open);         // Set open handler
    ws_client.set_message_handler(&on_message);   // Set message handler
    ws_client.set_close_handler(&on_close);       // Set close handler
    ws_client.set_tcp_init_handler(&on_tcp_init); // Set tcp init handler

    std::string server_uri = "ws://" + ROBOT_IP + ":5000"; // WebSocket server URI

    websocketpp::lib::error_code ec;
    client<websocketpp::config::asio>::connection_ptr con = ws_client.get_connection(server_uri, ec); // Get connection pointer

    if (ec)
    {
        std::cout << "Error: " << ec.message() << std::endl;
        return 1; // Exit if connection error occurs
    }
    connection_hdl hdl = con->get_handle();  // Get connection handle
    ws_client.connect(con);  // Connect to server
    std::cout << "Press Ctrl+C to exit." << std::endl;

    ros::AsyncSpinner spinner(4); // 线程数可根据需要调整
    spinner.start(); // 非阻塞

    std::cout << "ROS和WebSocket已启动，输入命令或Ctrl+C退出..." << std::endl;

    // 主线程继续运行（例如处理用户输入或WebSocket事件）
    while (ros::ok() && !should_exit) {
        ws_client.run(); // 处理WebSocket事件（非阻塞，需配合事件循环）
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // 清理
    ws_client.stop();
    spinner.stop();


    return 0;
}

