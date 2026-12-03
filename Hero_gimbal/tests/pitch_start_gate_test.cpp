#include "../feeder_fsm/gimbal_fsm.hpp"
#include <cassert>
#include <initializer_list>

int main()
{
    constexpr uint8_t UP = 1, DOWN = 2, MIDDLE = 3;
    Struct_Gimbal_FSM_Config config = {};
    config.angle_step = 0.11f;
    config.speed_scale = 95.0f;
    config.mouse_angle_scale = 0.013f;
    config.limit_angle = 1U;
    config.min_angle = -19.208f;
    config.max_angle = 32.17f;

    for (uint8_t s1 : {UP, DOWN, MIDDLE})
    for (uint8_t s2 : {UP, DOWN, MIDDLE})
    {
        if (s1 == DOWN && s2 == DOWN) continue;
        Class_Gimbal_FSM pitch;
        pitch.Init(config);
        Struct_Gimbal_Input input = {};
        input.s1 = DOWN;
        input.s2 = DOWN;
        pitch.Update(input, 12.0f);
        assert(pitch.Get_Control_Type() == GIMBAL_CONTROL_STOP);
        assert(pitch.Get_Control_Output() == 0.0f);

        input.s1 = s1;
        input.s2 = s2;
        input.is_keymouse = s1 == MIDDLE && s2 == MIDDLE;
        pitch.Update(input, 12.0f); // Neither stick nor mouse moves.
        const bool speed = s1 == DOWN || (s1 == UP && s2 == UP);
        assert(pitch.Get_Control_Type() ==
               (speed ? GIMBAL_CONTROL_SPEED : GIMBAL_CONTROL_ANGLE));
        assert(pitch.Get_Control_Output() == (speed ? 0.0f : 12.0f));
        pitch.Take_Mode_Changed_Flag();
        pitch.Update(input, 11.0f);
        assert(pitch.Get_Control_Output() == (speed ? 0.0f : 12.0f));
        // With stationary input, angle control holds the entry pose.
        if (!speed) assert(pitch.Get_Control_Output() - 11.0f == 1.0f);

        input.s1 = DOWN;
        input.s2 = DOWN;
        input.is_keymouse = false;
        pitch.Update(input, 11.0f);
        assert(pitch.Get_Control_Type() == GIMBAL_CONTROL_STOP);
        assert(pitch.Get_Control_Output() == 0.0f);
    }

    Class_Gimbal_FSM pitch;
    pitch.Init(config);
    Struct_Gimbal_Input input = {};
    input.s1 = DOWN;
    input.s2 = DOWN;
    pitch.Update(input, 12.0f);
    input.s1 = UP;
    input.s2 = UP;
    input.vision_ready = input.vision_fresh = true;
    input.vision_angle = 20.0f;
    pitch.Update(input, 12.0f);
    assert(pitch.Get_Mode_Command() == GIMBAL_MODE_VISION);
    assert(pitch.Get_Control_Output() == 12.0f);
    pitch.Take_Mode_Changed_Flag();
    pitch.Update(input, 12.0f);
    assert(pitch.Get_Control_Output() == 20.0f);
    input.s1 = input.s2 = 0;
    pitch.Update(input, 12.0f);
    assert(pitch.Get_Control_Type() == GIMBAL_CONTROL_STOP);
    assert(pitch.Get_Control_Output() == 0.0f);
}
