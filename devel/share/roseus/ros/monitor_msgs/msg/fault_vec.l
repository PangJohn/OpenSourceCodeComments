;; Auto-generated. Do not edit!


(when (boundp 'monitor_msgs::fault_vec)
  (if (not (find-package "MONITOR_MSGS"))
    (make-package "MONITOR_MSGS"))
  (shadow 'fault_vec (find-package "MONITOR_MSGS")))
(unless (find-package "MONITOR_MSGS::FAULT_VEC")
  (make-package "MONITOR_MSGS::FAULT_VEC"))

(in-package "ROS")
;;//! \htmlinclude fault_vec.msg.html


(defclass monitor_msgs::fault_vec
  :super ros::object
  :slots (_info_vec _module_fault_level ))

(defmethod monitor_msgs::fault_vec
  (:init
   (&key
    ((:info_vec __info_vec) ())
    ((:module_fault_level __module_fault_level) 0)
    )
   (send-super :init)
   (setq _info_vec __info_vec)
   (setq _module_fault_level (round __module_fault_level))
   self)
  (:info_vec
   (&rest __info_vec)
   (if (keywordp (car __info_vec))
       (send* _info_vec __info_vec)
     (progn
       (if __info_vec (setq _info_vec (car __info_vec)))
       _info_vec)))
  (:module_fault_level
   (&optional __module_fault_level)
   (if __module_fault_level (setq _module_fault_level __module_fault_level)) _module_fault_level)
  (:serialization-length
   ()
   (+
    ;; monitor_msgs/fault_info[] _info_vec
    (apply #'+ (send-all _info_vec :serialization-length)) 4
    ;; int32 _module_fault_level
    4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; monitor_msgs/fault_info[] _info_vec
     (write-long (length _info_vec) s)
     (dolist (elem _info_vec)
       (send elem :serialize s)
       )
     ;; int32 _module_fault_level
       (write-long _module_fault_level s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; monitor_msgs/fault_info[] _info_vec
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _info_vec (let (r) (dotimes (i n) (push (instance monitor_msgs::fault_info :init) r)) r))
     (dolist (elem- _info_vec)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;; int32 _module_fault_level
     (setq _module_fault_level (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get monitor_msgs::fault_vec :md5sum-) "3a902bc29c84dd13ce2fe6eb10733ead")
(setf (get monitor_msgs::fault_vec :datatype-) "monitor_msgs/fault_vec")
(setf (get monitor_msgs::fault_vec :definition-)
      "monitor_msgs/fault_info[]  info_vec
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



(provide :monitor_msgs/fault_vec "3a902bc29c84dd13ce2fe6eb10733ead")


