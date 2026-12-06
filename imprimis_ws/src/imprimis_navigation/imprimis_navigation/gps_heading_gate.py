"""GPS heading gate: hands the ZED-F9R's true-north heading to navsat_transform, but only once told to.

navsat_transform (use_odometry_yaw: false, wait_for_datum: false) sets its datum from the first heading it
receives, once it also has a GPS fix and odometry, and keeps that rotation between UTM and the map frame for
the rest of the run. Whatever error the heading has at that moment becomes a permanent rotation of every GPS
position and every fromLL waypoint about the datum: 1 degree is 0.35 m at 20 m, 3 degrees is 1 m. So this node
publishes nothing until the heading is known to be good, which for now a person decides: call begin_heading
(from the GPS panel) while RTK is fixed, fusion is working and the robot is still, ideally just after a
straight drive.

The heading is head_veh from UBX-NAV-PVT: the vehicle heading from the receiver's sensor fusion, in degrees
clockwise from true north. It is published as an ENU yaw (counter-clockwise from east, REP-103) in an Imu
message whose frame is base_link, so navsat_transform applies no extra rotation; leave its
magnetic_declination_radians and yaw_offset at 0, since this heading is already true north. Once publishing
starts it continues at the PVT rate until the node stops; navsat_transform ignores headings after its datum.

Topics in:   ubx_nav_pvt (ublox_ubx_msgs/UBXNavPVT)          heading, its validity and accuracy, RTK state
             ubx_esf_status (ublox_ubx_msgs/UBXEsfStatus)    sensor-fusion state, reported back on begin_heading
Topics out:  gps/absolute_heading_imu (sensor_msgs/Imu)      orientation only; nothing until begun
Services:    ~/begin_heading (std_srvs/Trigger)              start publishing; refused if head_veh is not valid
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from ublox_ubx_msgs.msg import CarrSoln, UBXEsfStatus, UBXNavPVT

FUSION_MODES = {
    UBXEsfStatus.FUSION_MODE_INITIALIZATION: 'initializing',
    UBXEsfStatus.FUSION_MODE_WORKING: 'working',
    UBXEsfStatus.FUSION_MODE_SUSPENDED: 'suspended',
    UBXEsfStatus.FUSION_MODE_DISABLED: 'disabled',
}
CARRIER_SOLUTIONS = {
    CarrSoln.CARRIER_SOLUTION_NO_CARRIER_RANGE_SOLUTION: 'no RTK',
    CarrSoln.CARRIER_SOLUTION_PHASE_WITH_FLOATING_AMBIGUITIES: 'RTK float',
    CarrSoln.CARRIER_SOLUTION_PHASE_WITH_FIXED_AMBIGUITIES: 'RTK fixed',
}
UNKNOWN_VARIANCE = 1e6      # roll and pitch: not provided, and navsat_transform only reads yaw


class GpsHeadingGate(Node):
    def __init__(self):
        super().__init__('gps_heading_gate')
        p = self.declare_parameter
        self.frame_id = p('frame_id', 'base_link').value             # head_veh is already the vehicle's heading
        self.max_pvt_age = p('max_pvt_age', 1.0).value               # s: older than this and begin_heading refuses
        start_automatically = p('start_automatically', False).value

        self.pvt = None
        self.pvt_time = None
        self.esf = None
        self.publishing = False

        self.pub = self.create_publisher(Imu, p('heading_topic', '/gps/absolute_heading_imu').value, 10)
        self.create_subscription(UBXNavPVT, p('pvt_topic', '/ubx_nav_pvt').value, self.pvt_cb, qos_profile_sensor_data)
        self.create_subscription(UBXEsfStatus, p('esf_status_topic', '/ubx_esf_status').value, self.esf_cb,
                                 qos_profile_sensor_data)
        self.create_service(Trigger, '~/begin_heading', self.begin_heading_cb)

        if start_automatically:
            self.check_automatic_start()
        self.get_logger().info(f'Waiting for {self.get_name()}/begin_heading before publishing the heading')

    def check_automatic_start(self):
        """Will decide on its own when the heading is good enough for the datum: RTK fixed, fusion working and
        calibrated, robot still, and head_veh agreeing with the RTK course over a recent straight drive."""
        raise NotImplementedError('start_automatically is not implemented yet; call begin_heading instead')

    def esf_cb(self, msg):
        self.esf = msg

    def pvt_cb(self, msg):
        self.pvt = msg
        self.pvt_time = self.get_clock().now()
        if not self.publishing:
            return
        if not msg.head_veh_valid:
            self.get_logger().warn('head_veh is not valid; not publishing this epoch', throttle_duration_sec=5.0)
            return
        self.pub.publish(self.to_imu(msg))

    def to_imu(self, pvt):
        # Clockwise from north (NED) to counter-clockwise from east (ENU)
        yaw = math.pi / 2 - math.radians(pvt.head_veh * 1e-5)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        yaw_sd = math.radians(pvt.head_acc * 1e-5)

        imu = Imu()
        imu.header.stamp = pvt.header.stamp
        imu.header.frame_id = self.frame_id
        imu.orientation.z = math.sin(yaw / 2)
        imu.orientation.w = math.cos(yaw / 2)
        imu.orientation_covariance = [UNKNOWN_VARIANCE, 0.0, 0.0,
                                      0.0, UNKNOWN_VARIANCE, 0.0,
                                      0.0, 0.0, yaw_sd ** 2]
        imu.angular_velocity_covariance[0] = -1.0       # -1: not provided
        imu.linear_acceleration_covariance[0] = -1.0
        return imu

    def status(self):
        pvt = self.pvt
        fusion = FUSION_MODES.get(self.esf.fusion_mode, str(self.esf.fusion_mode)) if self.esf else 'unknown'
        return (f'heading {pvt.head_veh * 1e-5:.1f} deg (accuracy {pvt.head_acc * 1e-5:.1f} deg), '
                f'{CARRIER_SOLUTIONS.get(pvt.carr_soln.status, str(pvt.carr_soln.status))}, '
                f'hAcc {pvt.h_acc / 1000:.2f} m, fusion {fusion}')

    def begin_heading_cb(self, request, response):
        if self.publishing:
            response.success = True
            response.message = 'Already publishing the heading'
            return response
        if self.pvt is None:
            response.success = False
            response.message = 'No UBX-NAV-PVT received yet'
            return response
        age = (self.get_clock().now() - self.pvt_time).nanoseconds / 1e9
        if age > self.max_pvt_age:
            response.success = False
            response.message = f'Last UBX-NAV-PVT is {age:.1f} s old'
            return response
        if not self.pvt.head_veh_valid:
            response.success = False
            response.message = f'head_veh is not valid yet (sensor fusion not ready): {self.status()}'
            return response

        self.publishing = True
        response.success = True
        response.message = f'Publishing the heading. At the start: {self.status()}'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GpsHeadingGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
