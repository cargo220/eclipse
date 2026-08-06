import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/workspaces/eclipse-test-2/install_verify_20260804/eclipse_pkg'
