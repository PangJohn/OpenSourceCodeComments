;; Auto-generated. Do not edit!


(when (boundp 'velodyne_msgs::VelodyneScan)
  (if (not (find-package "VELODYNE_MSGS"))
    (make-package "VELODYNE_MSGS"))
  (shadow 'VelodyneScan (find-package "VELODYNE_MSGS")))
(unless (find-package "VELODYNE_MSGS::VELODYNESCAN")
  (make-package "VELODYNE_MSGS::VELODYNESCAN"))

(in-package "ROS")
;;//! \htmlinclude VelodyneScan.msg.html
(if (not (find-package "MONITOR_MSGS"))
  (ros::roseus-add-msgs "monitor_msgs"))
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass velodyne_msgs::VelodyneScan
  :super ros::object
  :slots (_header _packets _fault_vec ))

(defmethod velodyne_msgs::VelodyneScan
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:packets __packets) ())
    ((:fault_vec __fault_vec) (instance monitor_msgs::fault_vec :init))
    )
   (send-super :init)
   (setq _header __header)
   (setq _packets __packets)
   (setq _fault_vec __fault_vec)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:packets
   (&rest __packets)
   (if (keywordp (car __packets))
       (send* _packets __packets)
     (progn
       (if __packets (setq _packets (car __packets)))
       _packets)))
  (:fault_vec
   (&rest __fault_vec)
   (if (keywordp (car __fault_vec))
       (send* _fault_vec __fault_vec)
     (progn
       (if __fault_vec (setq _fault_vec (car __fault_vec)))
       _fault_vec)))
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; velodyne_msgs/VelodynePacket[] _packets
    (apply #'+ (send-all _packets :serialization-length)) 4
    ;; monitor_msgs/fault_vec _fault_vec
    (send _fault_vec :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; velodyne_msgs/VelodynePacket[] _packets
     (write-long (length _packets) s)
     (dolist (elem _packets)
       (send elem :serialize s)
       )
     ;; monitor_msgs/fault_vec _fault_vec
       (send _fault_vec :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; velodyne_msgs/VelodynePacket[] _packets
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _packets (let (r) (dotimes (i n) (push (instance velodyne_msgs::VelodynePacket :init) r)) r))
     (dolist (elem- _packets)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;; monitor_msgs/fault_vec _fault_vec
     (send _fault_vec :deserialize buf ptr-) (incf ptr- (send _fault_vec :serialization-length))
   ;;
   self)
  )

(setf (get velodyne_msgs::VelodyneScan :md5sum-) "9f7549a9bafadfd792cd0fbc00cc5db7")
(setf (get velodyne_msgs::VelodyneScan :datatype-) "velodyne_msgs/VelodyneScan")
(setf (get velodyne_msgs::VelodyneScan :definition-)
      "# Velodyne LIDAR scan packets.
Header           header         # standard ROS message header
VelodynePacket[] packets        # vector of raw packets
monitor_msgs/fault_vec      fault_vec     # error information
================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

================================================================================
MSG: velodyne_msgs/VelodynePacket
# Raw Velodyne LIDAR packet.

time stamp              # packet timestamp
uint8[1206] data        # packet contents


================================================================================
MSG: monitor_msgs/fault_vec
monitor_msgs/fault_info[]  info_vec
int32   module_fault_level
================================================================================
MSG: monitor_msgs/fault_info
float64 timestamp_sec   ##故障发生时间
string  module_name		##故障模块或节点名称
int32   sequence_num	##消息数
int32   version			##版本号
int32   error_code		##故障码
int32   fault_level		##故障等级
string  msg				##故障描述
")



(provide :velodyne_msgs/VelodyneScan "9f7549a9bafadfd792cd0fbc00cc5db7")


