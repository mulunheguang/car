
(cl:in-package :asdf)

(defsystem "abot_find-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :std_msgs-msg
)
  :components ((:file "_package")
    (:file "DetectionInfo" :depends-on ("_package_DetectionInfo"))
    (:file "_package_DetectionInfo" :depends-on ("_package"))
    (:file "ObjectsStamped" :depends-on ("_package_ObjectsStamped"))
    (:file "_package_ObjectsStamped" :depends-on ("_package"))
  ))