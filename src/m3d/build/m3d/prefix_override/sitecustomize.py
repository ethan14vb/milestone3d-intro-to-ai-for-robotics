import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/calvin/milestone3d-intro-to-ai-for-robotics/src/m3d/install/m3d'
