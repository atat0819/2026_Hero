from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'communication_between_boards/boards_communication.cpp').read_text(encoding='utf-8-sig')
start = source.index('#define YAW_FRONT_OFFSET_DEG')
end = source.index('/**', source.index('HAL_StatusTypeDef YawOffset_SendToCan2'))
prefix = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
struct { float angle_deg; } mg4005_state[2];
struct Motor {
    bool online = false;
    bool isConnected(int slot, int) { assert(slot == 2); return online; }
} gimbal_motor;
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
namespace HAL { namespace CAN {
struct Frame { unsigned id, dlc; bool is_extended_id, is_remote_frame; uint8_t data[8]; };
enum class CanDeviceId { HAL_Can2 };
struct Bus {
    Frame sent{};
    Bus& get_device(CanDeviceId) { return *this; }
    bool send(const Frame& frame) { sent = frame; return true; }
};
Bus& get_can_bus_instance() { static Bus bus; return bus; }
}}
'''
suffix = r'''
void check(float expected) {
    assert(YawOffset_SendToCan2() == HAL_OK);
    auto frame = HAL::CAN::get_can_bus_instance().sent;
    assert(frame.id == 0x301 && frame.dlc == 8);
    assert(!frame.is_extended_id && !frame.is_remote_frame);
    float actual;
    memcpy(&actual, frame.data, sizeof(actual));
    assert(std::fabs(actual - expected) < 0.001f);
    assert(std::fabs(yaw_offset_deg - expected) < 0.001f);
    for (int i = 4; i < 8; ++i) assert(frame.data[i] == 0);
}
int main() {
    check(0.0f); // No feedback since startup.
    gimbal_motor.online = true;
    mg4005_state[1].angle_deg = 100.0f;
    check(79.637f);
    gimbal_motor.online = false;
    check(0.0f); // Stale nonzero encoder value must not reach chassis.
    gimbal_motor.online = true;
    mg4005_state[1].angle_deg = 350.0f;
    check(-30.363f); // Recovery retains calibration and wrapping.
}
'''
with tempfile.TemporaryDirectory(prefix='yaw_offset_test_') as tmp:
    cpp = Path(tmp) / 'test.cpp'
    exe = Path(tmp) / 'test.exe'
    cpp.write_text(prefix + source[start:end] + suffix, encoding='utf-8')
    subprocess.run(['g++', '-std=c++17', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: yaw offset startup, online, loss, recovery and CAN frame payload')
