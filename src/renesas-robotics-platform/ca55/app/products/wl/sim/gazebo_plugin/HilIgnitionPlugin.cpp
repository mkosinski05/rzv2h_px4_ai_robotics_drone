
#include "HilIgnitionPlugin.hh"

#include <gz/sim/Model.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/plugin/Register.hh>

#include <iostream>
#include <vector>
#include <cmath>
#include <cstring>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>

using namespace hil_plugin;

// Structs matching HilCan.h
struct CanFrame
{
    uint32_t id;
    uint8_t data[8];
    uint8_t dlc;
    bool isExtended;
};

struct HilPacket
{
    uint32_t header; // 0x48494C42
    uint8_t type;    // 0
    CanFrame frame;
} __attribute__((packed));

HilIgnitionPlugin::HilIgnitionPlugin()
{
    std::cerr << "[HilIgnitionPlugin] Constructor called!" << std::endl;
    // Initialize Joint Names
    jointNames_[0] = "left_front_joint_link";
    jointNames_[1] = "left_back_joint_link";
    jointNames_[2] = "right_front_joint_link";
    jointNames_[3] = "right_back_joint_link";
    jointNames_[4] = "left_wheel_joint_link";
    jointNames_[5] = "right_wheel_joint_link";

    // Directions (Must match app_main.cpp)
    motorDirs_[0] = -1.0f; // 0x01
    motorDirs_[1] = 1.0f;  // 0x02
    motorDirs_[2] = 1.0f;  // 0x03
    motorDirs_[3] = -1.0f; // 0x04
    motorDirs_[4] = -1.0f; // 0x05
    motorDirs_[5] = 1.0f;  // 0x06
}

HilIgnitionPlugin::~HilIgnitionPlugin()
{
    if (sockfd_ >= 0)
        close(sockfd_);
}

void HilIgnitionPlugin::Configure(const gz::sim::Entity &_entity,
                                  const std::shared_ptr<const sdf::Element> &_sdf,
                                  gz::sim::EntityComponentManager &_ecm,
                                  gz::sim::EventManager &_eventMgr)
{
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm))
    {
        std::cerr << "[HilIgnitionPlugin] Failed to find model" << std::endl;
        return;
    }

    std::cerr << "[HilIgnitionPlugin] Configuring for model: " << model.Name(_ecm) << std::endl;

    for (int i = 0; i < 6; ++i)
    {
        joints_[i + 1] = model.JointByName(_ecm, jointNames_[i]);
        if (joints_[i + 1] == gz::sim::kNullEntity)
        {
            std::cerr << "[HilIgnitionPlugin] Joint not found: " << jointNames_[i] << std::endl;
        }
        else
        {
            // Enable State Components
            if (!_ecm.Component<gz::sim::components::JointPosition>(joints_[i + 1]))
                _ecm.CreateComponent(joints_[i + 1], gz::sim::components::JointPosition());
            if (!_ecm.Component<gz::sim::components::JointVelocity>(joints_[i + 1]))
                _ecm.CreateComponent(joints_[i + 1], gz::sim::components::JointVelocity());
            if (!_ecm.Component<gz::sim::components::JointForceCmd>(joints_[i + 1]))
                _ecm.CreateComponent(joints_[i + 1], gz::sim::components::JointForceCmd({0.0}));

            // Set initial joint positions for standing pose
            // Leg joints (0-3): ~1.68 rad (96.26 degrees) - standing pose
            // Wheel joints (4-5): 0 rad
            float initialPos = (i < 4) ? 1.68f : 0.0f;
            _ecm.CreateComponent(joints_[i + 1],
                                 gz::sim::components::JointPositionReset({initialPos}));

            std::cerr << "[HilIgnitionPlugin] Joint " << jointNames_[i]
                      << " initial position: " << initialPos << " rad" << std::endl;
        }
    }

    InitUdp();
}

void HilIgnitionPlugin::InitUdp()
{
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0)
    {
        perror("[HilIgnitionPlugin] Socket failed");
        return;
    }

    // Non-blocking
    int flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in servaddr;
    memset(&servaddr, 0, sizeof(servaddr));
    servaddr.sin_family = AF_INET;
    servaddr.sin_addr.s_addr = INADDR_ANY;
    servaddr.sin_port = htons(55000); // Listening Port (Changed to 55000 to avoid JLink conflict)

    if (bind(sockfd_, (const struct sockaddr *)&servaddr, sizeof(servaddr)) < 0)
    {
        perror("[HilIgnitionPlugin] Bind failed");
        return;
    }

    std::cerr << "[HilIgnitionPlugin] Listening on UDP 55000" << std::endl;
}

void HilIgnitionPlugin::PostUpdate(const gz::sim::UpdateInfo &_info,
                                   const gz::sim::EntityComponentManager &_ecm)
{
    uint8_t buffer[1024];
    struct sockaddr_in cliaddr;
    socklen_t len = sizeof(cliaddr);

    // Read all available packets
    while (true)
    {
        int n = recvfrom(sockfd_, buffer, sizeof(buffer), 0, (struct sockaddr *)&cliaddr, &len);
        if (n < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                break;
            perror("recvfrom");
            break;
        }
        if (n > 0)
        {
            if (!remoteAddrSet_)
            {
                remoteAddr_ = cliaddr;
                remoteAddrSet_ = true;
                std::cerr << "[HilIgnitionPlugin] Connected to Agent at " << inet_ntoa(remoteAddr_.sin_addr) << std::endl;
            }
            HandlePacket(buffer, n, const_cast<gz::sim::EntityComponentManager &>(_ecm));
        }
    }

    // Optional: Send periodic feedbacks for all motors?
    // CyberGear protocol usually is Command -> Response.
    // So we only send response inside HandlePacket.
}

void HilIgnitionPlugin::HandlePacket(const uint8_t *data, size_t size, gz::sim::EntityComponentManager &_ecm)
{
    if (size < sizeof(HilPacket))
        return;

    const HilPacket *pkt = (const HilPacket *)data;
    if (pkt->header != 0x48494C42)
        return;
    if (pkt->type != 0)
        return; // Only CAN type

    // Extract Motor ID
    // 11-bit ID. Bits 9-5 are NodeID.
    uint16_t canId = pkt->frame.id;
    uint8_t nodeId = (canId >> 5) & 0x1F;
    uint8_t cmdId = canId & 0x1F;

    if (nodeId < 1 || nodeId > 6)
        return; // Invalid ID
    // 0x01 = Index 0 (Joint 1)
    int idx = nodeId - 1;
    auto joint = joints_[nodeId];
    if (joint == gz::sim::kNullEntity)
        return;

    // Check Command
    if (cmdId == 1)
    { // ENABLE
      // Reset Logic?
    }
    else if (cmdId == 0)
    { // DISABLE
        auto forceComp = _ecm.Component<gz::sim::components::JointForceCmd>(joint);
        if (forceComp)
            forceComp->Data() = {0.0};
    }
    else if (cmdId == 23)
    { // SET_TORQUE_MIT (23)
        // Decode
        MitCommand cmd = DecodeMitCommand(pkt->frame.data, nodeId);

        // Read Joint State (in JOINT radians)
        float jPos = 0.0f;
        float jVel = 0.0f;

        auto posComp = _ecm.Component<gz::sim::components::JointPosition>(joint);
        if (posComp && !posComp->Data().empty())
            jPos = posComp->Data()[0];

        auto velComp = _ecm.Component<gz::sim::components::JointVelocity>(joint);
        if (velComp && !velComp->Data().empty())
            jVel = velComp->Data()[0];

        // CRITICAL FIX: Unit conversion!
        // CyberGear protocol uses TURNS for position/velocity (see CyberGear.h):
        //   P_MIN = -16, P_MAX = 16 (turns)
        //   V_MIN = -50, V_MAX = 50 (turns/s)
        // Gazebo joints are in RADIANS and rad/s.
        // Conversion: 1 turn = 2*PI radians
        constexpr float TWO_PI = 2.0f * 3.14159265f;

        // Convert p_des, v_des from TURNS to RADIANS
        float p_des_rad = cmd.p_des * TWO_PI;
        float v_des_rad = cmd.v_des * TWO_PI;

        // Apply direction for correct motor convention
        float dir = motorDirs_[idx];

        // MIT Control Law (in RADIANS space, with direction applied):
        float pos_error = (p_des_rad - jPos * dir);
        float vel_error = (v_des_rad - jVel * dir);

        // Torque = Kp * pos_error + Kd * vel_error + t_ff
        // This t_joint is the torque needed at the JOINT (output shaft)
        float t_joint_raw = cmd.kp * pos_error + cmd.kd * vel_error + cmd.t_ff;

        // Apply direction to make torque act correctly on the joint
        float t_joint = t_joint_raw * dir;

        // Apply Torque Limits (we limit the output torque, not motor torque)
        // T_MAX = 12 Nm (motor), but at joint it's 12 * 8 = 96 Nm
        float T_JOINT_MAX = T_MAX * REDUCTION_RATIO;
        float T_JOINT_MIN = T_MIN * REDUCTION_RATIO;
        if (t_joint > T_JOINT_MAX)
            t_joint = T_JOINT_MAX;
        if (t_joint < T_JOINT_MIN)
            t_joint = T_JOINT_MIN;

        // Apply Force to Gazebo joint
        auto forceComp = _ecm.Component<gz::sim::components::JointForceCmd>(joint);
        if (forceComp)
        {
            forceComp->Data() = {t_joint};
            _ecm.SetChanged(joint, gz::sim::components::JointForceCmd::typeId, gz::sim::ComponentState::PeriodicChange);
        }

        // Send Feedback to firmware
        // Firmware expects feedback in MOTOR space (TURNS at motor shaft):
        //   processCanFrame(): position = (p_val * dir) / 8
        // Where p_val is motor shaft position in TURNS.
        // So: motor_turns = joint_radians / TWO_PI * REDUCTION_RATIO
        constexpr float TWO_PI_FB = 2.0f * 3.14159265f;
        float mPos = jPos / TWO_PI_FB * REDUCTION_RATIO * dir;
        float mVel = jVel / TWO_PI_FB * REDUCTION_RATIO * dir;
        float t_motor_fb = t_joint_raw;

        // DEBUG: Log command vs state at 1Hz per motor
        static int debugCounter[6] = {0, 0, 0, 0, 0, 0};
        if (++debugCounter[idx] >= 1000)
        { // ~1Hz at 1kHz control rate
            debugCounter[idx] = 0;
            std::cerr << "[HIL DEBUG] M" << (idx + 1) << " (" << jointNames_[idx] << ")"
                      << " | p_des=" << cmd.p_des << "t->" << p_des_rad << "rad"
                      << " kp=" << cmd.kp << " t_ff=" << cmd.t_ff
                      << " | jPos=" << jPos << "rad"
                      << " | err=" << pos_error << " T=" << t_joint << std::endl;
        }

        SendFeedback(nodeId, mPos, mVel, t_motor_fb, 30.0f);
    }
}

HilIgnitionPlugin::MitCommand HilIgnitionPlugin::DecodeMitCommand(const uint8_t *data, int motorId)
{
    // [pos(16), vel(12), kp(12), kd(12), torque(12)]
    // data[0,1] = pos
    // data[2] = vel high
    // data[3] = vel low | kp high
    // data[4] = kp low
    // data[5] = kd high
    // data[6] = kd low | torque high
    // data[7] = torque low

    uint16_t p_int = (data[0] << 8) | data[1];
    uint16_t v_int = (data[2] << 4) | (data[3] >> 4);
    uint16_t kp_int = ((data[3] & 0xF) << 8) | data[4];
    uint16_t kd_int = (data[5] << 4) | (data[6] >> 4);
    uint16_t t_int = ((data[6] & 0xF) << 8) | data[7];

    MitCommand cmd;
    cmd.p_des = UintToFloat(p_int, P_MIN, P_MAX, 16);
    cmd.v_des = UintToFloat(v_int, V_MIN, V_MAX, 12);
    cmd.kp = UintToFloat(kp_int, KP_MIN, KP_MAX, 12);
    cmd.kd = UintToFloat(kd_int, KD_MIN, KD_MAX, 12);
    cmd.t_ff = UintToFloat(t_int, T_MIN, T_MAX, 12);

    return cmd;
}

void HilIgnitionPlugin::SendFeedback(int motorId, float pos, float vel, float torque, float temp)
{
    if (!remoteAddrSet_)
        return;

    HilPacket pkt;
    pkt.header = 0x48494C42;
    pkt.type = 0;

    // Frame ID: Same command ID (23) | NodeID
    pkt.frame.id = (motorId << 5) | 23;
    pkt.frame.isExtended = false;
    pkt.frame.dlc = 8;

    // Pack
    uint16_t p_int = FloatToUint(pos, P_MIN, P_MAX, 16);
    uint16_t v_int = FloatToUint(vel, V_MIN, V_MAX, 16);
    uint16_t t_int = FloatToUint(torque, T_MIN, T_MAX, 16);    // Motor Torque
    uint16_t temp_int = FloatToUint(temp, -20.0f, 200.0f, 16); // Assuming constant temp

    // Layout: P(16), V(16), T(16), Temp(16)
    pkt.frame.data[0] = p_int >> 8;
    pkt.frame.data[1] = p_int & 0xFF;
    pkt.frame.data[2] = v_int >> 8;
    pkt.frame.data[3] = v_int & 0xFF;
    pkt.frame.data[4] = t_int >> 8;
    pkt.frame.data[5] = t_int & 0xFF;
    pkt.frame.data[6] = temp_int >> 8;
    pkt.frame.data[7] = temp_int & 0xFF;

    sendto(sockfd_, &pkt, sizeof(pkt), 0, (struct sockaddr *)&remoteAddr_, sizeof(remoteAddr_));
}

uint16_t HilIgnitionPlugin::FloatToUint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    if (x < x_min)
        x = x_min;
    else if (x > x_max)
        x = x_max;
    return (uint16_t)((x - x_min) * ((float)((1 << bits) - 1)) / span);
}

float HilIgnitionPlugin::UintToFloat(uint16_t x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    return ((float)x * span / ((float)((1 << bits) - 1))) + x_min;
}

GZ_ADD_PLUGIN(hil_plugin::HilIgnitionPlugin,
              gz::sim::System,
              hil_plugin::HilIgnitionPlugin::ISystemConfigure,
              hil_plugin::HilIgnitionPlugin::ISystemPostUpdate)
