import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/misys/shared_dir/sim_ws/install/f1tenth_gym_ros'
