"""Observable estimator diagnostics. Times use ROS sim time, not Gazebo ground truth."""
import math


def planar_pose(position, q):
    return (position.x, position.y,
            math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))


def movement(a, b):
    return math.dist(a[:2], b[:2]), abs(math.remainder(a[2]-b[2], math.tau))


class EstimatorHealth:
    def __init__(self):
        self.odom_seen = self.map_tf_seen = self.pose_since = None
        self.pose = self.local_tf = self.reference_tf = None
        self.map_pose = None
        self.jump_at = None
        self.jump_armed = False

    def arm_jump_check(self):
        self.jump_at = None
        self.jump_armed = True

    def receive_odom(self, now, pose):
        self.odom_seen = now
        point = planar_pose(pose.position, pose.orientation)
        if self.pose is None or max(movement(point, self.pose)) > 1e-6:
            self.pose, self.pose_since = point, now
            self.reference_tf = self.local_tf

    def receive_tf(self, now, transforms):
        for item in transforms:
            key = item.header.frame_id, item.child_frame_id
            if key == ("map", "odom"):
                self.map_tf_seen = now
                tf = item.transform
                pose = planar_pose(tf.translation, tf.rotation)
                if self.jump_armed and self.map_pose is not None:
                    dx, yaw = movement(pose, self.map_pose)
                    if dx >= .35 or yaw >= .35:
                        self.jump_at = now
                self.map_pose = pose
            if key == ("odom", "base_link"):
                tf = item.transform
                self.local_tf = planar_pose(tf.translation, tf.rotation)

    def status(self, now):
        odom_age = (now-self.odom_seen)/1e9 if self.odom_seen is not None else None
        tf_age = (now-self.map_tf_seen)/1e9 if self.map_tf_seen is not None else None
        still = (now-self.pose_since)/1e9 if self.pose_since is not None else None
        stale_pose = 0.0
        if self.local_tf is not None and self.reference_tf is not None and odom_age is not None and odom_age < .25:
            dx, dyaw = movement(self.local_tf, self.reference_tf)
            if dx >= .025 or dyaw >= .05:
                stale_pose = still
        # Freshness uses receipt time because SLAM future-dates map->odom.
        scores = {"odom_stop": odom_age or 0.0, "tf_loss": tf_age or 0.0, "odom_freeze": stale_pose}
        if self.jump_at is not None and now-self.jump_at <= 300_000_000:
            return {"level": "critical", "reason": "pose_jump", "odom_age_s": odom_age,
                    "tf_age_s": tf_age, "pose_unchanged_s": still, "freeze_s": stale_pose}
        reason = max(scores, key=scores.get)
        age = scores[reason]
        level = "critical" if age >= .65 else "warning" if age >= .35 else "normal"
        return {"level": level, "reason": reason if level != "normal" else None,
                "odom_age_s": odom_age, "tf_age_s": tf_age, "pose_unchanged_s": still,
                "freeze_s": stale_pose}
