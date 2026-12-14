#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auto_logger.py - automatic run logger for the DIP course project.

Starts a rosbag for the small control topics, watches /course_project/status,
and when the course node has been silent for a few seconds (or this node is
stopped) it packs everything into a timestamped folder and tar.gz:

  logs/run_YYYYmmdd_HHMMSS/
      run.bag
      course_project_log.csv
      course_terminal.log
      course_debug.mp4
      course.yaml
      rostopic_list.txt
      rosnode_list.txt
      rosparam_dump.yaml
      meta.txt
  logs/run_YYYYmmdd_HHMMSS.tar.gz

Camera recording is off by default because a raw RealSense bag is large.
Use _record_camera:=true if you really need it.
"""

import os
import shutil
import socket
import subprocess
import tarfile
import time
from datetime import datetime

import rospy
from std_msgs.msg import String


def _run(cmd, **kwargs):
    try:
        return subprocess.check_output(cmd, stderr=subprocess.STDOUT,
                                       text=True, **kwargs).strip()
    except Exception as exc:  # noqa: BLE001
        return "ERROR: %s" % exc


class AutoLogger(object):
    def __init__(self):
        self.out_dir = os.path.expanduser(
            rospy.get_param("~out_dir", "~/DIP-Course-Design/logs"))
        self.record_camera = bool(rospy.get_param("~record_camera", False))
        self.status_topic = rospy.get_param("~status_topic", "/course_project/status")
        self.silence_timeout = float(rospy.get_param("~silence_timeout", 8.0))
        self.startup_timeout = float(rospy.get_param("~startup_timeout", 180.0))
        self.max_bag_mb = int(rospy.get_param("~max_bag_mb", 300))

        os.makedirs(self.out_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.run_dir = os.path.join(self.out_dir, "run_" + stamp)
        os.makedirs(self.run_dir, exist_ok=True)

        self.bag_proc = None
        self.bag_path = os.path.join(self.run_dir, "run.bag")
        self.last_status = None
        self.status_count = 0
        self.start_time = time.time()
        self.done = False
        self.lock = None  # rospy uses a global lock; finalize is single-threaded

        rospy.loginfo("auto_logger: run dir = %s", self.run_dir)
        rospy.loginfo("auto_logger: camera bag = %s (change with _record_camera:=true)",
                      self.record_camera)

        self._start_bag()
        self._write_meta()
        self.sub = rospy.Subscriber(self.status_topic, String, self._on_status,
                                    queue_size=20)
        self.timer = rospy.Timer(rospy.Duration(1.0), self._tick)
        rospy.on_shutdown(self.finalize)

    def _on_status(self, msg):
        self.last_status = time.time()
        self.status_count += 1

    def _bag_topics(self):
        topics = ["/cmd_vel", "/imu/data", "/odom", self.status_topic]
        if self.record_camera:
            topics.append("/camera/color/image_raw")
        return topics

    def _start_bag(self):
        rosbag = shutil.which("rosbag")
        if rosbag is None:
            rospy.logwarn("auto_logger: rosbag not found; bag will be empty")
            return
        cmd = [rosbag, "record", "-O", self.bag_path,
               "--split", "--size=%d" % self.max_bag_mb] + self._bag_topics()
        log_path = os.path.join(self.run_dir, "rosbag.log")
        self._bag_log = open(log_path, "w")
        try:
            self.bag_proc = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                             stdout=self._bag_log,
                                             stderr=subprocess.STDOUT,
                                             start_new_session=True)
            rospy.loginfo("auto_logger: rosbag pid=%s topics=%s",
                          self.bag_proc.pid, ",".join(self._bag_topics()))
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("auto_logger: cannot start rosbag: %s", exc)
            self.bag_proc = None

    def _tick(self, _event):
        now = time.time()
        if self.status_count == 0:
            if now - self.start_time > self.startup_timeout:
                rospy.logwarn("auto_logger: no status for %.0fs; finalizing",
                              self.startup_timeout)
                self.finalize()
            return
        if self.last_status is not None and now - self.last_status > self.silence_timeout:
            rospy.loginfo("auto_logger: status silent for %.1fs; finalizing",
                          now - self.last_status)
            self.finalize()

    def _copy_if_exists(self, src, dst_name=None):
        if not src or not os.path.exists(src):
            return False
        dst = os.path.join(self.run_dir, dst_name or os.path.basename(src))
        try:
            if os.path.isdir(src):
                shutil.copytree(src, dst, dirs_exist_ok=True)
            else:
                shutil.copy2(src, dst)
            return True
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("auto_logger: copy %s failed: %s", src, exc)
            return False

    def _find_file(self, name):
        candidates = [
            os.path.join(os.getcwd(), name),
            os.path.join(os.path.expanduser("~/DIP-Course-Design"), name),
            os.path.join(os.path.dirname(self.out_dir), name),
        ]
        for path in candidates:
            if os.path.exists(path):
                return path
        return None

    def _write_meta(self):
        meta = [
            "run_dir: %s" % self.run_dir,
            "date: %s" % datetime.now().isoformat(timespec="seconds"),
            "host: %s" % socket.gethostname(),
            "user: %s" % os.environ.get("USER", ""),
            "cwd: %s" % os.getcwd(),
            "ros distro: %s" % _run(["rosversion", "-d"]),
            "course_project: %s" % _run(["rospack", "find", "course_project"]),
            "camera bag: %s" % self.record_camera,
            "status topic: %s" % self.status_topic,
        ]
        with open(os.path.join(self.run_dir, "meta.txt"), "w") as f:
            f.write("\n".join(meta) + "\n")

    def _stop_bag(self):
        if self.bag_proc is None:
            return
        try:
            self.bag_proc.send_signal(2)  # SIGINT so rosbag writes the index
            self.bag_proc.wait(timeout=8)
        except Exception:
            try:
                self.bag_proc.kill()
            except Exception:
                pass
        self.bag_proc = None
        try:
            self._bag_log.close()
        except Exception:
            pass

    def _collect(self):
        self._copy_if_exists(self._find_file("course_project_log.csv"))
        self._copy_if_exists(self._find_file("course_debug.mp4"))
        self._copy_if_exists(os.path.join(os.path.dirname(self.out_dir),
                                          "logs", "course_terminal.log"),
                             "course_terminal.log")
        # config snapshot
        pkg = _run(["rospack", "find", "course_project"])
        if pkg and not pkg.startswith("ERROR"):
            self._copy_if_exists(os.path.join(pkg, "config", "course.yaml"),
                                 "course.yaml")
        # topic/node/param snapshots
        with open(os.path.join(self.run_dir, "rostopic_list.txt"), "w") as f:
            f.write(_run(["rostopic", "list"]) + "\n")
        with open(os.path.join(self.run_dir, "rosnode_list.txt"), "w") as f:
            f.write(_run(["rosnode", "list"]) + "\n")
        with open(os.path.join(self.run_dir, "rosparam_dump.yaml"), "w") as f:
            f.write(_run(["rosparam", "dump"]) + "\n")
        with open(os.path.join(self.run_dir, "README.txt"), "w") as f:
            f.write(
                "Automatic run log from course_project.\n"
                "run.bag: /cmd_vel, /imu/data, /odom, /course_project/status"
                + (" + /camera/color/image_raw" if self.record_camera else "")
                + "\ncourse_project_log.csv: node CSV\n"
                "course_debug.mp4: annotated debug video (if enabled)\n"
                "course_terminal.log: course node terminal output\n"
                "course.yaml: config snapshot\n"
            )

    def finalize(self):
        if self.done:
            return
        self.done = True
        rospy.loginfo("auto_logger: finalizing %s", self.run_dir)
        try:
            self.timer.shutdown()
        except Exception:
            pass
        self._stop_bag()
        self._collect()
        # refresh meta with final stats
        with open(os.path.join(self.run_dir, "meta.txt"), "a") as f:
            f.write("status messages: %d\n" % self.status_count)
            f.write("finished: %s\n" % datetime.now().isoformat(timespec="seconds"))
            f.write("bag bytes: %d\n" % self._dir_size(self.run_dir))
        archive = self.run_dir + ".tar.gz"
        try:
            with tarfile.open(archive, "w:gz") as tar:
                tar.add(self.run_dir, arcname=os.path.basename(self.run_dir))
            rospy.loginfo("auto_logger: archive = %s (%.1f MB)", archive,
                          os.path.getsize(archive) / 1e6)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("auto_logger: tar failed: %s", exc)
        rospy.loginfo("auto_logger: done. Copy the run_*.tar.gz to USB/PC.")
        # Give the shell a moment before the tab returns to bash.
        time.sleep(1.0)
        rospy.signal_shutdown("auto_logger finished")

    @staticmethod
    def _dir_size(path):
        total = 0
        for root, _dirs, files in os.walk(path):
            for name in files:
                try:
                    total += os.path.getsize(os.path.join(root, name))
                except OSError:
                    pass
        return total


def main():
    rospy.init_node("auto_logger", anonymous=False)
    AutoLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
