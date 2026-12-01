import sys
if sys.prefix == '/local/standlm/robotarm/.pixi/envs/default':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/local/standlm/robotarm/src/ur_moveit_py/install/ur_moveit_py'
