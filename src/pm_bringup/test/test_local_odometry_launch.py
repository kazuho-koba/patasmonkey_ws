"""実機を起動せず、分離構成でだけ推定と合成をまとめることを検証する。"""
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from pm_bringup import stack_launch


def test_local_odometry_launch(monkeypatch):
    actions = {}
    original = stack_launch.Node

    def capture(**kwargs):
        action = original(**kwargs)
        actions[kwargs['executable']] = action
        return action

    monkeypatch.setattr(stack_launch, 'Node', capture)
    description = stack_launch.create_launch_description(drive_default=False)
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['use_local_odometry_pair'] == 'true'
    names = ['local_odometry_pair', 'attitude_height_observer_node',
             'local_odometry_composer_node']
    for mode in ['separated_offroad', 'separated_projected', 'legacy',
                 'ekf_3d_no_accel', 'ekf_3d_accel']:
        for choice in ['true', 'false']:
            context.launch_configurations.update(localization_mode=mode,
                                                 use_local_odometry_pair=choice)
            enabled = [n for n in names if actions[n].condition.evaluate(context)]
            expected = names[:1] if choice == 'true' else names[1:]
            assert enabled == (expected if mode.startswith('separated_') else [])
