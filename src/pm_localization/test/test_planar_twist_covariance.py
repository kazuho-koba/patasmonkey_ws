"""2D仮想観測への分散置換で不定行列を作らないことを検証。"""
import numpy as np
from pm_localization.planar_twist_covariance_node import planar_twist_covariance


def test_preserves_planar_marginal_and_survives_foxy_force_two_d():
    # vxとvzに強い相関がある正常な3D分布。
    source = np.eye(6)*.01
    source[0,2] = source[2,0] = .009
    source[0,1] = source[1,0] = .001
    assert np.linalg.eigvalsh(source).min() > 0
    broken = source.copy()
    for i in (2,3,4):broken[i,i] = 1e-6
    assert np.linalg.eigvalsh(broken).min() < 0
    result = planar_twist_covariance(source)
    idx = np.ix_([0,1,5],[0,1,5])
    assert np.array_equal(result[idx],source[idx])
    for i in (2,3,4):result[i,i] = 1e-6
    assert np.linalg.eigvalsh(result).min() >= 0


def test_correlated_full_rank_covariance_keeps_planar_measurement_information():
    rng = np.random.default_rng(791)
    a = rng.normal(size=(6,6));source = a@a.T
    result = planar_twist_covariance(source)
    assert np.allclose(result[:2,:2],source[:2,:2])
    assert np.linalg.eigvalsh(result).min() >= 0
    assert not result[0,2] and not result[1,3]


def test_projected_wheel_large_unknown_variance_also_needs_marginalization():
    from pm_localization.horizontal_velocity_projection_node import project_twist
    cov = np.diag([.005,1e6,1e6,.01,.01,.1])
    _, projected = project_twist([1.,0.,0.,0.,0.,0.],cov,.1,.2,np.eye(2)*.001)
    broken = projected.copy()
    for i in (2,3,4):broken[i,i]=1e-6
    assert np.linalg.eigvalsh(broken).min()<0
    result=planar_twist_covariance(projected)
    for i in (2,3,4):result[i,i]=1e-6
    assert np.linalg.eigvalsh(result).min()>=0


def test_integrated_gate_preserves_original_and_planar_outputs():
    """採用後だけ平面用を追加配信し、不正な共分散では元の出力を維持する。"""
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.parameter import Parameter
    from pm_localization.vio_twist_gate_node import VioTwistGateNode

    class Receiver:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    rclpy.init(args=['--ros-args', '-p', 'publish_planar_twist:=true'])
    node = VioTwistGateNode()
    try:
        assert node.get_parameter('publish_planar_twist').type_ == Parameter.Type.BOOL
        assert node.planar_publisher is not None
        raw = Receiver()
        planar = Receiver()
        node.publisher = raw
        node.planar_publisher = planar
        msg = Odometry()
        covariance = np.eye(6)
        covariance[0, 2] = covariance[2, 0] = .125
        msg.twist.covariance = covariance.ravel().tolist()
        msg.twist.twist.linear.x = .25
        node.callback(msg)
        assert not raw.messages and not planar.messages

        node.forwarding = True
        node.callback(msg)
        assert raw.messages == [msg]
        result = planar.messages[0]
        assert result.twist.twist == msg.twist.twist
        assert result.header == msg.header
        np.testing.assert_array_equal(result.twist.covariance,
                                      planar_twist_covariance(covariance).ravel())
        np.testing.assert_array_equal(msg.twist.covariance, covariance.ravel())

        msg.twist.covariance[0] = -1.
        node.callback(msg)
        assert len(raw.messages) == 2
        assert len(planar.messages) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
