from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
header = (root / 'feeder_fsm/friction_fsm.hpp').read_text(encoding='utf-8-sig')
source = (root / 'feeder_fsm/friction_fsm.cpp').read_text(encoding='utf-8-sig')
source = source.replace('#include "../user/core/BSP/RemoteControl/DT7.hpp"',
                        'namespace BSP { namespace REMOTE_CONTROL { struct RemoteController '
                        '{ enum { UP = 1, DOWN = 2, MIDDLE = 3 }; }; }}')
harness = r'''
#include "friction_fsm.hpp"
#include <cassert>
int main() {
    Class_Friction_FSM fsm;
    fsm.Init();
    Struct_Friction_Input input = {0, 0, true, true};
    fsm.Update(input, 0, 0, 0);
    fsm.Update(input, 0, 0, 0);
    assert(fsm.Get_Left_Control_Output() == 4400.0f * LEFT_EXPECTED);
    assert(fsm.Get_Right_Control_Output() == 4400.0f * RIGHT_EXPECTED);
    assert(fsm.Get_Bottom_Control_Output() == 4400.0f * BOTTOM_EXPECTED);
    for (int i = 0; i < 200; ++i) fsm.TIM_Calculate_PeriodElapsedCallback();
    fsm.Update(input, 4400.0f * LEFT_EXPECTED, 4400.0f * RIGHT_EXPECTED, 4400.0f * BOTTOM_EXPECTED);
    assert(fsm.Is_Ready());
    fsm.Update(input, -4400.0f * LEFT_EXPECTED, 4400.0f * RIGHT_EXPECTED, 4400.0f * BOTTOM_EXPECTED);
    assert(!fsm.Is_Ready());
    input.friction_on = false;
    fsm.Update(input, 0, 0, 0);
    assert(fsm.Get_Left_Control_Output() == 0 && fsm.Get_Right_Control_Output() == 0 && fsm.Get_Bottom_Control_Output() == 0);
}
'''
with tempfile.TemporaryDirectory(prefix='friction_fsm_test_') as tmp:
    tmp = Path(tmp)
    # Preserve the original relative include layout in the temporary test copy.
    (tmp / 'feeder_fsm').mkdir()
    (tmp / 'user/core/Alg/FSM').mkdir(parents=True)
    (tmp / 'user/core/Alg/FSM/alg_fsm.hpp').write_bytes((root / 'user/core/Alg/FSM/alg_fsm.hpp').read_bytes())
    (tmp / 'feeder_fsm/friction_fsm.cpp').write_text(source, encoding='utf-8')
    (tmp / 'test.cpp').write_text(harness, encoding='utf-8')
    for directions in ((1, 1, 1), (-1, 1, -1), (1, -1, 1)):
        configured = header
        for name, value in zip(('LEFT', 'RIGHT', 'BOTTOM'), directions):
            declaration = f'static constexpr float {name}_DIRECTION = 1.0f;'
            assert declaration in header, f'Missing configurable {name} direction'
            configured = configured.replace(declaration, f'static constexpr float {name}_DIRECTION = {value}.0f;')
        (tmp / 'feeder_fsm/friction_fsm.hpp').write_text(configured, encoding='utf-8')
        exe = tmp / 'test.exe'
        args = [f'-D{name}_EXPECTED={value}' for name, value in zip(('LEFT', 'RIGHT', 'BOTTOM'), directions)]
        subprocess.run(['g++', '-std=c++17', '-I', str(tmp / 'feeder_fsm'), *args,
                        str(tmp / 'test.cpp'), str(tmp / 'feeder_fsm/friction_fsm.cpp'),
                        str(root / 'user/core/Alg/FSM/alg_fsm.cpp'), '-I', str(tmp / 'user/core/Alg/FSM'), '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
print('PASS: default and reversed directions, readiness and stop')

