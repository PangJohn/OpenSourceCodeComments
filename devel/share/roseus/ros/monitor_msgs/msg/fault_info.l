;; Auto-generated. Do not edit!


(when (boundp 'monitor_msgs::fault_info)
  (if (not (find-package "MONITOR_MSGS"))
    (make-package "MONITOR_MSGS"))
  (shadow 'fault_info (find-package "MONITOR_MSGS")))
(unless (find-package "MONITOR_MSGS::FAULT_INFO")
  (make-package "MONITOR_MSGS::FAULT_INFO"))

(in-package "ROS")
;;//! \htmlinclude fault_info.msg.html


(defclass monitor_msgs::fault_info
  :super ros::object
  :slots (_timestamp_sec _module_name _sequence_num _version _error_code _fault_level _msg ))

(defmethod monitor_msgs::fault_info
  (:init
   (&key
    ((:timestamp_sec __timestamp_sec) 0.0)
    ((:module_name __module_name) "")
    ((:sequence_num __sequence_num) 0)
    ((:version __version) 0)
    ((:error_code __error_code) 0)
    ((:fault_level __fault_level) 0)
    ((:msg __msg) "")
    )
   (send-super :init)
   (setq _timestamp_sec (float __timestamp_sec))
   (setq _module_name (string __module_name))
   (setq _sequence_num (round __sequence_num))
   (setq _version (round __version))
   (setq _error_code (round __error_code))
   (setq _fault_level (round __fault_level))
   (setq _msg (string __msg))
   self)
  (:timestamp_sec
   (&optional __timestamp_sec)
   (if __timestamp_sec (setq _timestamp_sec __timestamp_sec)) _timestamp_sec)
  (:module_name
   (&optional __module_name)
   (if __module_name (setq _module_name __module_name)) _module_name)
  (:sequence_num
   (&optional __sequence_num)
   (if __sequence_num (setq _sequence_num __sequence_num)) _sequence_num)
  (:version
   (&optional __version)
   (if __version (setq _version __version)) _version)
  (:error_code
   (&optional __error_code)
   (if __error_code (setq _error_code __error_code)) _error_code)
  (:fault_level
   (&optional __fault_level)
   (if __fault_level (setq _fault_level __fault_level)) _fault_level)
  (:msg
   (&optional __msg)
   (if __msg (setq _msg __msg)) _msg)
  (:serialization-length
   ()
   (+
    ;; float64 _timestamp_sec
    8
    ;; string _module_name
    4 (length _module_name)
    ;; int32 _sequence_num
    4
    ;; int32 _version
    4
    ;; int32 _error_code
    4
    ;; int32 _fault_level
    4
    ;; string _msg
    4 (length _msg)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float64 _timestamp_sec
       (sys::poke _timestamp_sec (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; string _module_name
       (write-long (length _module_name) s) (princ _module_name s)
     ;; int32 _sequence_num
       (write-long _sequence_num s)
     ;; int32 _version
       (write-long _version s)
     ;; int32 _error_code
       (write-long _error_code s)
     ;; int32 _fault_level
       (write-long _fault_level s)
     ;; string _msg
       (write-long (length _msg) s) (princ _msg s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float64 _timestamp_sec
     (setq _timestamp_sec (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; string _module_name
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _module_name (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;; int32 _sequence_num
     (setq _sequence_num (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; int32 _version
     (setq _version (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; int32 _error_code
     (setq _error_code (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; int32 _fault_level
     (setq _fault_level (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; string _msg
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _msg (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(setf (get monitor_msgs::fault_info :md5sum-) "be53caad19cf8325000fdb2e7c5cd275")
(setf (get monitor_msgs::fault_info :datatype-) "monitor_msgs/fault_info")
(setf (get monitor_msgs::fault_info :definition-)
      "float64 timestamp_sec   ##故障发生时间
string  module_name		##故障模块或节点名称
int32   sequence_num	##消息数
int32   version			##版本号
int32   error_code		##故障码
int32   fault_level		##故障等级
string  msg				##故障描述
")



(provide :monitor_msgs/fault_info "be53caad19cf8325000fdb2e7c5cd275")


