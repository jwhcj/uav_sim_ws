# cloud_self_filter（TODO，尚未实现）

占位目录，目前没有 package.xml，catkin 会忽略它。

现状：仿真里打到机身的点（约 0.32 m，每帧十几个）已经被 FAST_LIO 的 `preprocess/blind: 0.5`
滤掉，`/cloud_registered` 中没有自身点，所以当前闭环不需要这个节点。

需要实现时再明确：输入/输出话题、机体包围盒尺寸、是否也要给 ego-planner 用。
