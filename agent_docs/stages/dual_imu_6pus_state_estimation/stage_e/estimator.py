"""Same ROS driver-free Stage D estimator, with actual actuator state fields."""
from core import StageECore
import live_estimator as retained
retained.LiveCore=StageECore
if __name__=='__main__':retained.main()
