
(cl:in-package :asdf)

(defsystem "ros_map_edit-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "SignalPoseNav" :depends-on ("_package_SignalPoseNav"))
    (:file "_package_SignalPoseNav" :depends-on ("_package"))
  ))