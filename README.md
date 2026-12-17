

# ROS2-TMS-FOR-CONSTRUCTION
ROS2-TMS-FOR-CONSTRUCTION is an IoRT (Internet of Robots and Things) library for construction applications developed based on ROS2-TMS.

<!-- https://github.com/irvs/ros2_tms_for_construction/assets/63947554/d7fb02dd-37d9-4d72-aa2c-a2c2d6f7824a -->


https://github.com/user-attachments/assets/e012bd0a-70f3-4610-8db2-69d5f41116a7


## ROS2-TMS

ROS2-TMS is an IoRT (Internet of Robotic Things) library for TMS (Town Management System), which is the management system of an informationally structured environment (ISE). ROS2-TMS is designed on the basis of [ROS-TMS](https://github.com/irvs/ros_tms/wiki) and adopts the state-of-the-art robot middleware, ROS2. This system integrates various information collected by distributed sensors, stores it in an on-line database, plans appropriate service tasks, and manages and executes robot's motion.

Wiki page : [https://github.com/irvs/ros2_tms/wiki/ROS2-TMS](https://github.com/irvs/ros2_tms/wiki/ROS2-TMS)

ROS2-TMS was developed as a part of "**MyIoT Store**" in "**MyIoT Project**" supported by the Cabinet Office (CAO), **Cross-ministerial Strategic Innovation Promotion Program (SIP)**, “An intelligent knowledge processing infrastructure, integrating physical and virtual domains” (funding agency: NEDO).

## ROS2-TMS-FOR-CONSTRUCTION

ROS2-TMS-FOR-CONSTRUCTION is supported by Council for Science, Technology and Innovation(CSTI), Cross-ministerial Strategic Innovation Promotion Program(SIP), the 3rd period of SIP
“Smart Infrastructure Management System” Grant Number JPJ012187 (Funding agency: Public Works Research
Institute).

<!-- Project page: [https://moonshot-cafe-project.org/en/](https://moonshot-cafe-project.org/en/) -->

Project page: [https://sip-icas-project.org/](https://sip-icas-project.org/)

### Architecture

![](docs/ros2_tms_for_construction_architecture_2.png)

## Major Changes (December 2026)

The `feature/primitive` branch has been merged into `main` ([#109](https://github.com/irvs/ros2_tms_for_construction/pull/109)). The way tasks are described has changed, and **task data and Behavior Trees (BTs) created before this merge do not run as they are**. If you are updating an existing environment, see [Migrating from the previous version](#migrating-from-the-previous-version).

### Task → Subtask → Primitive hierarchy

Previously, a task was a BT that directly combined "subtasks", each of which was a C++ node that moved a machine. These nodes are now called **primitives**, and the word **subtask** now means a reusable BT that groups primitives, like a function.

| Layer | Role | Implementation | Stored in (`rostmsdb`) |
| --- | --- | --- | --- |
| Task | The whole job, started by `task_id` | BT (XML) combining subtasks and primitives | `task` collection |
| Subtask | A reusable procedure with parameters, such as "excavate and release" | BT (XML) combining primitives and other subtasks | `subtask` collection |
| Primitive | A single machine motion, such as "follow waypoints" or "swing" | ROS 2 action server (C++) in [tms_ts_primitive](tms_ts/tms_ts_primitive/) | - |

A new procedure can therefore be added by writing a BT. C++ is needed only for a new kind of machine motion.

Primitives are called from a BT through `LeafNodeExcavator`, `LeafNodeCrawlerDump` and `LeafNodeBulldozer`. They are implemented per machine type, and `model_name` selects the target machine (the ROS namespace of the primitive).

#### Defining a subtask

Write the values to be passed in as `$name$`. This is the main part of [subtask_dump_release.xml](tms_ts/tms_ts_manager/config/subtask/CrawlerDump/subtask_dump_release.xml):

```xml
<Sequence>
    <Action ID="LeafNodeCrawlerDump" model_name="$model_name$" primitive_name="primitive_crawlerdump_release_soil" read_direction="" record_name="$dump_up_angle$"/>
    <Delay delay_msec="$time$">
        <Action ID="LeafNodeCrawlerDump" model_name="$model_name$" primitive_name="primitive_crawlerdump_release_soil" read_direction="" record_name="$dump_down_angle$"/>
    </Delay>
</Sequence>
```

#### Calling a subtask

Use the `ExecuteSubtask` node, and pass additional parameters to `subtask_parameters` in the form `key:value,key:value`:

```xml
<Action ID="ExecuteSubtask" model_name="mst110cr" subtask_name="subtask_dump_release"
        subtask_parameters="dump_up_angle:release_angle_up,dump_down_angle:release_angle_down,time:5000"
        machine_record_name="" terminate_condition=""/>
```

When a task starts, the task scheduler replaces each `ExecuteSubtask` with the subtask's BT read from the database, and then executes the resulting single tree. Note the following:

- Subtasks can call other subtasks, up to 10 levels of nesting.
- If a subtask is not in the database, the task is not started.
- A `$name$` that is not given a value is replaced with `none`, and a warning is logged.
- Values in `subtask_parameters` cannot contain `,`, and no attribute of `ExecuteSubtask` can contain `/`.
- The tree ID of a subtask must be `BehaviorTree`.

#### Registering a subtask

Save the XML file under [tms_ts_manager/config](tms_ts/tms_ts_manager/config/) and run the following commands. The file name without its directory becomes the `subtask_name`.

```
cd ~/ros2-tms-for-construction_ws
colcon build --packages-select tms_ts_manager && source install/setup.bash
ros2 run tms_ts_manager subtask_generator.py --ros-args -p bt_tree_xml_file_name:=subtask/CrawlerDump/subtask_dump_release
```

> **Note**
>
> To update a registered subtask, delete the old document from the `subtask` collection first (e.g., with MongoDB Compass). Otherwise, two documents with the same name remain and the old one may be executed.

Tasks are registered with `task_generator.py` as before ([Chapter 3](CHAPTER3.md)). Subtask definitions are in [config/subtask](tms_ts/tms_ts_manager/config/subtask/), and tasks that call them are in [config/execute_subtask](tms_ts/tms_ts_manager/config/execute_subtask/).

### Other important changes

- **Excavator motions are split into planning and execution.** `primitive_excavator_change_pose_plan` plans a motion and saves it to the database, and `primitive_excavator_change_pose_execute_from_plan` executes it. Plans can be chained with `previous_target_record_name`, and listing several records separated by commas in `target_record_name` executes them as one continuous motion. The former excavate, release, gather and level nodes are replaced by subtasks built from these two primitives.

- **Task schedulers can be launched per machine.** `tms_ts_machine_excavater.launch.py`, `tms_ts_machine_crawlerdunp.launch.py` and `tms_ts_machine_bulldozer.launch.py` start only the nodes for one machine:

    ```
    ros2 launch tms_ts_launch tms_ts_machine_crawlerdunp.launch.py robot_name:=<machine name> task_ids:='[<task_id>]'
    ```

    With these files, the Groot ports depend on the task: the publisher port is `1665 + task_id` and the server port is `1776 + task_id`.

- **The BT is now ticked at 10 Hz.** It was previously ticked without any wait, so do not rely on BT nodes reacting faster than 100 ms.

- **More logic can be written in the BT.** Nodes were added for reading, writing and searching arrays and values in MongoDB, for calculation, and for waiting. `ConditionalExpression` can also compare strings. All nodes are listed in [additional_nodes.xml](tms_ts/tms_ts_manager/config/additional_nodes.xml).

### Migrating from the previous version

1. **Install the added dependencies.** GTK 3 is now required for the build, and `opera_tools` and the packages for MST110CR and D37PXi-24 were added. See [setup.md](setup.md).

2. **Update `tms_if_for_opera`.** The excavator action definitions were unified into `TmsRpExcavator.action`, so older versions of `tms_if_for_opera` are not compatible. Use the latest `main` branch.

    ```
    cd ~/ros2-tms-for-construction_ws/src/tms_if_for_opera
    git switch main && git pull
    ```

3. **Remove the old package and rebuild.** `tms_ts_subtask` was replaced by `tms_ts_primitive`.

    ```
    cd ~/ros2-tms-for-construction_ws
    rm -rf build/tms_ts_subtask install/tms_ts_subtask
    colcon build && source install/setup.bash
    ```

4. **Update the database.** The `subtask` collection is now required, and the `task_id`s of the provided tasks have changed.

    ```
    cd ~/ros2-tms-for-construction_ws/src/ros2_tms_for_construction/demo
    unzip rostmsdb_collections.zip
    mongorestore --drop rostmsdb_collections/dump
    ```

    > **Warning**
    >
    > `--drop` deletes the existing collections of the same names before restoring. Back up your own tasks and parameters with `mongodump` first.

    Then specify one of the provided tasks (1 to 8) with `task_id:=<task_id>` when launching. The default value in `tms_ts_construction.launch.py` (44) is not included in this data.

5. **Rewrite your own BTs and launch files** according to the table below, and register the tasks again.

    | Before | After |
    | --- | --- |
    | Package `tms_ts_subtask` | `tms_ts_primitive` |
    | Executables `subtask_<machine>_<motion>` | `primitive_<machine>_<motion>` |
    | Port `subtask_name` of `LeafNode*` | `primitive_name` |
    | Port `record_name` of `LeafNodeExcavator` | `target_record_name` (and `previous_target_record_name`) |
    | Node `BlackboardValueReaderMongo` | `MongoValueReader` |
    | `subtask_excavator_change_pose` | `primitive_excavator_change_pose_plan` + `primitive_excavator_change_pose_execute_from_plan` |
    | `subtask_excavator_excavate_simple`, `_release_simple`, `_gather`, `_level` | Subtasks in [config/subtask/Excavator](tms_ts/tms_ts_manager/config/subtask/Excavator/) |

## Setup
There are two ways to set up ROS2-TMS for Construction: by entering individual commands directly or by using scripts.  
It is recommended to use **Cyclone DDS** as the RMW.

1. [Enter individual commands directly](setup.md)
2. Using scripts. 

    ```
    cd
    mkdir -p ~/ros2-tms-for-construction_ws/src && cd ~/ros2-tms-for-construction_ws/src
    git clone https://github.com/irvs/ros2_tms_for_construction.git
    cd ros2_tms_for_construction
    . setup.sh
    ```

## File Structure

ROS2-TMS-FOR-CONSTRUCTION consists of the following packages. The details of each package are as follows:

### tms_db

-  [tms_db_manager](tms_db/tms_db_manager)

   ROS2-TMS database manager. This package has tms_db_reader(_gridfs) and tms_db_writer(_gridfs) nodes.

### tms_msg

-  [tms_msg](tms_msg)

   sensing_msgs is a package that contains .msg files for sensing process.

### tms_sd

- [tms_sd_ground](tms_sd/tms_sd_ground)

  tms_sd_ground is a package for formatting OccupancyGrid msg to Tmsdb msg and sending it to tms_db_writer.

  The received OccupancyGrid msg is a heatmap showing the hardness of the ground.

- [tms_sd_terrain](tms_sd/tms_sd_terrain)

  tms_sd_terrain is a package for handling point cloud data of static and dynamic terrain.

  The received PointCloud2 msg is a point cloud data of terrain.

  Static terrain refers to terrain that does not change during construction operations. And dynamic terrain refers to terrain that changes during construction work.

- [tms_sd_theta](tms_sd/tms_sd_theta/)

  tms_sd_theta is a package for formatting CompressedImage msg to Tmsdb msg and sending it to tms_db_writer.

  The received CompressedImage msg is the jpeg image taken by a 360-degree camera.  

### tms_sp

- [tms_sp_machine](tms_sp/tms_sp_machine/)

  tms_sp_machine is a package for handling data realated to construction machines.


- [tms_sp_sensing](tms_sp/tms_sp_sensing/)

  tms_sp_sensing is a package  to update dynamic parameters stored in mongoDB based on ros topic sent from another pc.

### tms_ss

- [tms_ss_terrain_static](tms_ss/tms_ss_terrain_static)

  tms_ss_terrain_static is a package for handling point cloud data of static terrain.

  The received PointCloud2 msg is a point cloud data of terrain.

### tms_tf

- [tms_tf_gui](tms_tf/tms_tf_gui/)

  tms_tf_gui is a package for transforming construction data (ex. machine's location, terrain and hardness of ground) using GUI tools.

### tms_ts
- [tms_ts_launch](tms_ts/tms_ts_launch/)
  
  tms_ts_launch_ts is a  package for specifying and executing tasks to run the actual construction machinery.
  

- [tms_ts_primitive](tms_ts/tms_ts_primitive/)

  tms_ts_primitive is a package that contains primitives, the nodes that execute individual motions of construction machinery, and the utility nodes used in Behavior Trees.
  
  If you want to implement new primitives, please refer programs in the tms_ts_primitive directory.

- [tms_ts_manager](tms_ts/tms_ts_manager/)

  tms_ts_manager is a package that contains the main program of task schedular, the Behavior Tree files of tasks and subtasks, and the scripts to register them in the database.

- [sensing_msgs](tms_ts/sensing_msgs/)
  
  sensing_msgs is a package that contains .msg files for sensing process.

### tms_ur

- [tms_ur_button_input](tms_ur/tms_ur_button_input)

  tms_ur_button_input is a package that searches data in mongodb for the corresponding task when the GUI button is pressed, and passes the corresponding task sequence to the task scheduler.

- [tms_ur_construction](tms_ur/tms_ur_construction)

  tms_ur_construction is a package that retrieves environmental data stored in tms_db, such as construction machinery positions, orientations, and terrain information, and visualizes them in cyberspace.


## Demo

Here are some demonstrations. Before starting the demonstrations, each terminal must be set up with the following commands.

```
cd ~/ros2-tms-for-construction_ws
source install/setup.bash
```

1. [Try running the task schedular](CHAPTER1.md)
2. [Try running the task schedular with OperaSim-PhysX](CHAPTER2.md)
3. [Insert new task data to tms_db](CHAPTER3.md)
4. [How to update parameters in mongodb based on topics from sensing pc](CHAPTER4.md)
5. [How to Use the Global Blackboard](CHAPTER5.md)
6. [Store and get data simultaneously in real-time](CHAPTER6.md)
7. [Get the position and joint angle data from DB](CHAPTER7.md)
<!-- 8. [Try running the actual OPERA-compatible construction machinery](#8-Try-running-the-actual-opera-compatible-construction-machinery) -->




<!-- ### 8. Try running the actual OPERA-compatible construction machinery

※ Execution of this section requires a actual OPERA-compatible construction machinery.

First, in accordance with the instructions outlined in section 4, specify the task_id of the task data you wish to execute and run the following command to launch the task management mechanism of ROS2-TMS for Construction.

#### For operating actual OPERA-compatible construction machinery ZX200

< LOCAL PC > 

```
# Open the 1st terminal
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch tms_if_for_opera tms_if_for_opera.launch.py

# Open the 2nd terminal
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch tms_if_for_opera tms_if_for_opera.launch.py

# Open the 2nd terminal
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch tms_ts_launch tms_ts_construction.launch.py
```

< REMOTE PC >

```
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch zx200_bringup vehicle.launch.py
```

#### For operating the actual OPOERA-compatible construction machinery IC120

< LOCAL PC >
```
# Open the 1st terminal
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch ic120_bringup ic120_remote.launch.py

# Open the 3rd terminal
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch tms_ts_launch tms_ts_construction.launch.py
```

< REMOTE PC >
```
cd ~/ros2-tms-for-construction_ws && source install/setup.bash
ros2 launch ic120_bringup ic120_vehicle.launch.py
``` -->



## Version Information

* Date : 2022.8.19 (since 2022.8.19 ROS2-TMS-FOR-CONSTRUCTION / since 2019.2.14 ROS2-TMS / since 2012.5.1 ROS-TMS / since 2005.11.1 TMS)  

* Ubuntu 22.04 LTS 64BIT  

* ROS2 Humble Hawksbill : https://docs.ros.org/en/humble/Installation.html   

* mongodb 6.0  

* pymongo 4.3.3

* open3d 0.16.0

* numpy 1.22.3

* catkin-pkg 0.5.2

* empy 3.3.4

* lark 1.1.3

* setuptools 58.2.0

* numpy-quaternion 2022.4.3
