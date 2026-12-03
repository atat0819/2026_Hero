from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
task = (root / 'RtosTask/can_send_task.cpp').read_text(encoding='utf-8-sig')
fsm = (root / 'feeder_fsm/gimbal_fsm.cpp').read_text(encoding='utf-8-sig')
header = (root / 'feeder_fsm/gimbal_fsm.hpp').read_text(encoding='utf-8-sig')
for token in ('PitchStartDecision', 'Update_Pitch_Start_Gate', 'pitch_hold_zero',
              'pitch_start_locked_', 'pitch_came_from_double_down_',
              'pitch_neutral_seen_', 'pitch_mouse_still_seen_'):
    assert token not in task + fsm + header, f'Pitch still has start gate: {token}'
assert 'if (pitch_gimbal_fsm.Get_Control_Type() == GIMBAL_CONTROL_STOP)' in task
assert 'gimbal_motor.ctrl_Torque(1, 1, (int16_t)pitch_control_output)' in task

# Substitute only the remote switch constants to avoid STM32 host dependencies.
fsm = fsm.replace('#include "../user/core/BSP/RemoteControl/DT7.hpp"',
                  'namespace BSP { namespace REMOTE_CONTROL { struct RemoteController '
                  '{ enum { UP = 1, DOWN = 2, MIDDLE = 3 }; }; }}')
with tempfile.TemporaryDirectory(prefix='pitch_start_test_') as tmp:
    source = Path(tmp) / 'gimbal_fsm.cpp'
    exe = Path(tmp) / 'test.exe'
    source.write_text(fsm, encoding='utf-8')
    subprocess.run(['g++', '-std=c++17',
                    '-I', (root / 'feeder_fsm').as_posix(),
                    (root / 'tests/pitch_start_gate_test.cpp').as_posix(), source.as_posix(),
                    (root / 'user/core/Alg/FSM/alg_fsm.cpp').as_posix(),
                    '-o', exe.as_posix()], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: all switch exits, stationary remote/mouse, angle hold, vision and STOP')
