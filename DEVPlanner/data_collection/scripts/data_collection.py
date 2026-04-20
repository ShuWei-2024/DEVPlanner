import rospy
import rospkg
import numpy as np
from traj_utils.msg import TrajPoints
import os


class DataCollection():
    def __init__(self):
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('data_collection')

        self.save_dir = pkg_path + "/data"
        self.file_num = 0
        self.save_file_path = self.save_dir + "/trajPoints" + str(self.file_num) + ".npz"
        self.target_num = rospy.get_param("~target_num")
        self.data_num_per_file = rospy.get_param("~data_num_per_file")
        self.data_num = 0
        
        if not os.path.exists(self.save_dir):
            os.mkdir(self.save_dir)

        self.points_list = list()
        self.duration_list = list()
        self.callback_init()
        
        rospy.loginfo("Data Collection Node Ready!")


    def callback_init(self):
        self.traj_sub = rospy.Subscriber("traj_points", TrajPoints, self.traj_callback, queue_size=10)


    def traj_callback(self, msg):
        if self.data_num < self.target_num:
            points = np.array([[pt.x, pt.y, pt.z] for pt in msg.traj_points], dtype=np.float32)
            self.points_list.append(points)
            self.duration_list.append(msg.duration)
            
            if(len(self.points_list) >= self.data_num_per_file):
                self.points_list_length = 0
                
                np.savez(self.save_file_path, *self.points_list, duration=np.array([self.duration_list]))
                
                self.points_list.clear()
                self.duration_list.clear()
                self.file_num += 1
                self.save_file_path = self.save_dir + "/trajPoints" + str(self.file_num) + ".npz"
                self.data_num += self.data_num_per_file


    def test_npz(self):
        data = np.load(self.save_file_path)
        print("duration: ", data['duration'])

        for each in data:
            if(each.startswith("arr")):
                points_arr = data[each]
                print(each)
                print("shape: ", points_arr.shape)
                print("start: ", points_arr[0, ...])
                print("end: ", points_arr[-1, ...])
                print("dist: ", np.linalg.norm(points_arr[0, ...]-points_arr[-1, ...]))


if __name__ == "__main__":
    rospy.init_node('data_collection', anonymous=False)

    data_collection = DataCollection()
    # data_collection.test_npz()

    rospy.spin()
