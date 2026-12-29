# Everyone visible right now, at 2-5 Hz. Publish an empty list when nobody is seen.
std_msgs/Header header          # stamp of the image; any TF frame
frida_interfaces/PersonState[] people
