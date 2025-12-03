
(cl:in-package :asdf)

(defsystem "monitor_msgs-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "fault_info" :depends-on ("_package_fault_info"))
    (:file "_package_fault_info" :depends-on ("_package"))
    (:file "fault_vec" :depends-on ("_package_fault_vec"))
    (:file "_package_fault_vec" :depends-on ("_package"))
  ))