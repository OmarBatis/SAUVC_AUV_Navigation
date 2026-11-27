import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/oasb/SAUVC_AUV_Navigation_v4.0/SAUVC_AUV_Navigation/install/object_detection'
