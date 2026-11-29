import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
BUILD = os.path.join(ROOT, "build", "host")
SIM = os.path.join(BUILD, "ecu_sim")
SIL_LIB = os.path.join(BUILD, "libdbw_sil.so")
VECTORS = os.path.join(BUILD, "frame_vectors")
