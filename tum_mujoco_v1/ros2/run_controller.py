import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'tcmax_balance_bridge'))
from tcmax_balance_bridge.controller_node import main
if __name__=='__main__':main()
