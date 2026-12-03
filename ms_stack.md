```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash

# U-Net v1
ros2 launch bringup race.launch.py profile:=safe use_model:=true model_dir:=models/unet_v1 camera_serial:=25320907

# ResNet-18 v3
ros2 launch bringup race.launch.py profile:=safe use_model:=true model_dir:=models/resnet18_v3 camera_serial:=25320907
```

```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh noimage 1203_0000   # 카메라 원본 영상만 빼고 전부 녹화 (용량 절약)
```


```zsh
cd ~/2026AUTOLAB_team2 && bash -c 'source install/setup.bash && python3 tools/bag_viz/export_bag.py ~/2026AUTOLAB_bags/1203_1554'
```



```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
ros2 launch bringup race.launch.py profile:=safe planner:=dwa course:=cw profile:=safe use_model:=true model_dir:=models/unet_v1 camera_serial:=25320907
