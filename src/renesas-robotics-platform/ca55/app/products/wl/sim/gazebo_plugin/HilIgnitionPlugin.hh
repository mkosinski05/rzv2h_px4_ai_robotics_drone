
#ifndef HIL_IGNITION_PLUGIN_HH_
#define HIL_IGNITION_PLUGIN_HH_

#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <memory>
#include <thread>
#include <mutex>
#include <netinet/in.h>

namespace hil_plugin
{
    class HilIgnitionPlugin : public gz::sim::System,
                              public gz::sim::ISystemConfigure,
                              public gz::sim::ISystemPostUpdate
    {
    public:
        HilIgnitionPlugin();
        ~HilIgnitionPlugin() override;

        void Configure(const gz::sim::Entity &_entity,
                       const std::shared_ptr<const sdf::Element> &_sdf,
                       gz::sim::EntityComponentManager &_ecm,
                       gz::sim::EventManager &_eventMgr) override;

        void PostUpdate(const gz::sim::UpdateInfo &_info,
                        const gz::sim::EntityComponentManager &_ecm) override;

    private:
        void InitUdp();
        void HandlePacket(const uint8_t *data, size_t size, gz::sim::EntityComponentManager &_ecm);

        // Motor Control Helpers
        struct MitCommand
        {
            float p_des, v_des, kp, kd, t_ff;
        };

        MitCommand DecodeMitCommand(const uint8_t *data, int motorId);
        void SendFeedback(int motorId, float pos, float vel, float torque, float temp);

        // Helper to convert float/uint
        uint16_t FloatToUint(float x, float x_min, float x_max, int bits);
        float UintToFloat(uint16_t x, float x_min, float x_max, int bits);

        // UDP
        int sockfd_ = -1;
        struct sockaddr_in remoteAddr_;
        bool remoteAddrSet_ = false;

        // Joint Entities
        gz::sim::Entity joints_[7]; // 1-based index (1..6)
        std::string jointNames_[7];
        float motorDirs_[7]; // Direction reversal

        // Hardcoded Constants (CyberGear)
        const float P_MIN = -16.0f;
        const float P_MAX = 16.0f;
        const float V_MIN = -50.0f;
        const float V_MAX = 50.0f;
        const float KP_MIN = 0.0f;
        const float KP_MAX = 500.0f;
        const float KD_MIN = 0.0f;
        const float KD_MAX = 5.0f;
        const float T_MIN = -12.0f;
        const float T_MAX = 12.0f;

        const float REDUCTION_RATIO = 8.0f; // Internal reduction ratio? Or external?
                                            // Wait, CyberGear HIL usually wants output shaft values.
                                            // Firmware divides by 8.0. So Plugin (Motor) must MULTIPLY by 8.0 for "Internal" state?
                                            // Let's check logic: FW: _lastFeedback.position = (p_val * _dir) / 8.0f;
                                            // So p_val (from motor) is PRE-GEAR (Internal).
                                            // Gazebo Joint is POST-GEAR (Output).
                                            // So Plugin must convert Output -> Internal to send to FW.
                                            // Internal = Output * 8.0.
    };
}

#endif
