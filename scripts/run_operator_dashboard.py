#!/usr/bin/env python3
"""Start the local browser dashboard for X650 ROS/Isaac simulations."""
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from operator_dashboard.server import main

if __name__=='__main__':
    main()
