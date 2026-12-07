import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/root/workspaces/ece-383-final-project-barker/guard_ws/install/guard_robot'
