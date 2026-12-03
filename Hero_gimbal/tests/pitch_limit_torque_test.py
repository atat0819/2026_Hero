from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
task = (root / 'RtosTask/can_send_task.cpp').read_text(encoding='utf-8-sig')
start = task.index('        if (yaw_control_output >  2048.0f)')
end = task.index('        // vofa', start)
assert task.index('pitch_control_output += pitch_ude_output;') < start

# Execute the actual final output path, replacing only the CAN device.
source = r'''
#include <cassert>
#include <cstdint>
struct Config {
    uint8_t limit_angle = 1U;
    float min_angle = -19.208f;
    float max_angle = 32.17f;
} pitch_gimbal_fsm_config;
struct Motor {
    int16_t yaw = 0, pitch = 0;
    void ctrl_Torque(uint8_t id, uint8_t, int16_t torque) {
        if (id == 1) pitch = torque;
        else yaw = torque;
    }
} gimbal_motor;
float yaw_control_output, pitch_control_output, pitch_last_control_output;
float pitch_current_angle;
void Send(float angle, float torque) {
    pitch_current_angle = angle;
    pitch_control_output = torque;
    yaw_control_output = -3000.0f;
''' + task[start:end] + r'''
}
void Check(float angle, float torque, float expected) {
    Send(angle, torque);
    assert(pitch_control_output == expected);
    assert(pitch_last_control_output == expected);
    assert(gimbal_motor.pitch == static_cast<int16_t>(expected));
    assert(gimbal_motor.yaw == -2048);
}
int main() {
    const float low = pitch_gimbal_fsm_config.min_angle;
    const float high = pitch_gimbal_fsm_config.max_angle;
    for (float angle : {low - 1.0f, low}) {
        Check(angle, -100.0f, 0.0f);
        Check(angle, 100.0f, 100.0f);
        Check(angle, 0.0f, 0.0f);
    }
    for (float angle : {high, high + 1.0f}) {
        Check(angle, 100.0f, 100.0f);
        Check(angle, -100.0f, -100.0f);
        Check(angle, 0.0f, 0.0f);
    }
    Check(low + 0.001f, -100.0f, -100.0f);
    Check(high - 0.001f, 100.0f, 100.0f);
    Check(0.0f, 3000.0f, 2048.0f);
    Check(0.0f, -3000.0f, -2048.0f);
    Check(low, 3000.0f, 2048.0f);
    Check(high, 3000.0f, 2048.0f);
    Check(high, -3000.0f, -2048.0f);
    pitch_gimbal_fsm_config.limit_angle = 0U;
    Check(low - 1.0f, -100.0f, -100.0f);
    Check(high + 1.0f, 100.0f, 100.0f);
}
'''
source = '#include <initializer_list>\n' + source
with tempfile.TemporaryDirectory(prefix='pitch_limit_test_') as tmp:
    cpp = Path(tmp) / 'test.cpp'
    exe = Path(tmp) / 'test.exe'
    cpp.write_text(source, encoding='utf-8')
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra',
                    str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: Pitch lower protection, upper bidirectional torque, release, final CAN/UDE output and Yaw isolation')
