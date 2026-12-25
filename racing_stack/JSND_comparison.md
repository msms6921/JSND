# racing_stack → JSND 변경 비교

[racing_stack 기준 커밋](https://github.com/F1TENTH2026/racing_stack/tree/e6ddbbce9391dd5f3d106f1be15fa4f15fdd2cd3) → [JSND 비교 커밋](https://github.com/msms6921/JSND/tree/8571d8630525b2ac812332c0d8b654365e1b3e47)

JSND가 4커밋 앞선다. 추가 88개, 수정 3개, 삭제와 이름 변경은 없다. 텍스트 기준 +2,790줄 / −15줄이며 바이너리 39개는 줄 수에서 제외했다.

## 동작 차이

- mapping과 실차 race에서 joy_node가 기본 실행된다. 별도로 실행 중이라면 launch_joy:=false로 중복 실행을 피할 수 있다. 기본 joy_device_id는 0이다.
- 기존에는 LB를 누른 메시지에서만 수동 명령을 갱신했다. JSND는 LB를 한 번 누르면 해제 후에도 수동 입력을 계속 갱신하고 다시 누르면 idle로 전환해 0 명령을 보낸다. RB는 새로 누를 때 자율주행을 선택하며 재입력으로 꺼지지 않는다.
- 제어기, 센서 드라이버, 공통 설정 파일은 동일하다. 새 맵별 경로와 구간 설정에 따라 주행 결과는 달라질 수 있다.

## 커밋 이력

- [66b0e14](https://github.com/msms6921/JSND/commit/66b0e14fcc7e7bf2ea131914e2f70875cf82f2f5) Document native Jazzy setup and add 8437 map
- [a669a99](https://github.com/msms6921/JSND/commit/a669a998a46075a2196c03de5cb170fdf84289f4) Remove simulation section from README
- [2091417](https://github.com/msms6921/JSND/commit/2091417c8772d87f76eafcb73f402474481c16a7) Add laptop Conda Jazzy pitwall setup guide
- [8571d86](https://github.com/msms6921/JSND/commit/8571d8630525b2ac812332c0d8b654365e1b3e47) Update launch files, mux node, add new maps and web panel


## 코드 및 문서 9개

|구분|파일|추가 줄|삭제 줄|
|---|---|---:|---:|
|추가|[`README.md`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/README.md)|176|0|
|추가|[`READMEforlaptop.md`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/READMEforlaptop.md)|337|0|
|수정|[`stack_master/launch/mapping.launch.xml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/launch/mapping.launch.xml)|11|4|
|수정|[`stack_master/launch/race.launch.xml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/launch/race.launch.xml)|10|0|
|추가|[`stack_master/scripts/clean_map_png.py`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/scripts/clean_map_png.py)|201|0|
|수정|[`stack_master/scripts/simple_mux_node.py`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/scripts/simple_mux_node.py)|23|11|
|추가|[`stack_master/web_panel/index.html`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/web_panel/index.html)|711|0|
|추가|[`stack_master/web_panel/live_param_set.py`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/web_panel/live_param_set.py)|43|0|
|추가|[`stack_master/web_panel/server.py`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/web_panel/server.py)|835|0|

## 맵 자료 82개

|구분|파일|추가 줄|삭제 줄|
|---|---|---:|---:|
|추가|[`stack_master/maps/11_16_3/11_16_3.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/11_16_3.pbstream)|-|-|
|추가|[`stack_master/maps/11_16_3/11_16_3.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/11_16_3.png)|-|-|
|추가|[`stack_master/maps/11_16_3/11_16_3.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/11_16_3.yaml)|6|0|
|추가|[`stack_master/maps/11_16_3/11_16_3_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/11_16_3_clean_preview.png)|-|-|
|추가|[`stack_master/maps/11_16_3/11_16_3_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/11_16_3_raw.png)|-|-|
|추가|[`stack_master/maps/11_16_3/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/11_16_3/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/11_16_3/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_16_3/speed_scaling.yaml)|29|0|
|추가|[`stack_master/maps/11_18_3/11_18_3.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_3/11_18_3.pbstream)|-|-|
|추가|[`stack_master/maps/11_18_3/11_18_3_v2.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_3/11_18_3_v2.pbstream)|-|-|
|추가|[`stack_master/maps/11_18_3/11_18_3_v2.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_3/11_18_3_v2.png)|-|-|
|추가|[`stack_master/maps/11_18_3/11_18_3_v2.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_3/11_18_3_v2.yaml)|6|0|
|추가|[`stack_master/maps/11_18_4/11_18_4.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/11_18_4.pbstream)|-|-|
|추가|[`stack_master/maps/11_18_4/11_18_4.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/11_18_4.png)|-|-|
|추가|[`stack_master/maps/11_18_4/11_18_4.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/11_18_4.yaml)|6|0|
|추가|[`stack_master/maps/11_18_4/11_18_4_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/11_18_4_clean_preview.png)|-|-|
|추가|[`stack_master/maps/11_18_4/11_18_4_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/11_18_4_raw.png)|-|-|
|추가|[`stack_master/maps/11_18_4/backup/speed_scaling.20261118_191836.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/backup/speed_scaling.20261118_191836.yaml)|11|0|
|추가|[`stack_master/maps/11_18_4/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/11_18_4/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/11_18_4/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_4/speed_scaling.yaml)|35|0|
|추가|[`stack_master/maps/11_18_5/11_18_5.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/11_18_5.pbstream)|-|-|
|추가|[`stack_master/maps/11_18_5/11_18_5.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/11_18_5.png)|-|-|
|추가|[`stack_master/maps/11_18_5/11_18_5.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/11_18_5.yaml)|6|0|
|추가|[`stack_master/maps/11_18_5/11_18_5_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/11_18_5_clean_preview.png)|-|-|
|추가|[`stack_master/maps/11_18_5/11_18_5_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/11_18_5_raw.png)|-|-|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_192914.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_192914.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193403.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193403.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193433.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193433.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193445.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193445.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193502.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193502.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193627.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193627.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/backup/speed_scaling.20261118_193645.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/backup/speed_scaling.20261118_193645.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/11_18_5/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/11_18_5/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_5/speed_scaling.yaml)|11|0|
|추가|[`stack_master/maps/11_18_6/11_18_6.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/11_18_6.pbstream)|-|-|
|추가|[`stack_master/maps/11_18_6/11_18_6.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/11_18_6.png)|-|-|
|추가|[`stack_master/maps/11_18_6/11_18_6.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/11_18_6.yaml)|6|0|
|추가|[`stack_master/maps/11_18_6/11_18_6_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/11_18_6_clean_preview.png)|-|-|
|추가|[`stack_master/maps/11_18_6/11_18_6_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/11_18_6_raw.png)|-|-|
|추가|[`stack_master/maps/11_18_6/backup/speed_scaling.20261118_200425.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/backup/speed_scaling.20261118_200425.yaml)|11|0|
|추가|[`stack_master/maps/11_18_6/backup/speed_scaling.20261118_200501.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/backup/speed_scaling.20261118_200501.yaml)|35|0|
|추가|[`stack_master/maps/11_18_6/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/11_18_6/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/11_18_6/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_18_6/speed_scaling.yaml)|35|0|
|추가|[`stack_master/maps/11_30_1/11_30_1.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/11_30_1.pbstream)|-|-|
|추가|[`stack_master/maps/11_30_1/11_30_1.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/11_30_1.png)|-|-|
|추가|[`stack_master/maps/11_30_1/11_30_1.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/11_30_1.yaml)|6|0|
|추가|[`stack_master/maps/11_30_1/11_30_1_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/11_30_1_clean_preview.png)|-|-|
|추가|[`stack_master/maps/11_30_1/11_30_1_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/11_30_1_raw.png)|-|-|
|추가|[`stack_master/maps/11_30_1/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/11_30_1/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/11_30_1/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/11_30_1/speed_scaling.yaml)|11|0|
|추가|[`stack_master/maps/12_22_1/12_22_1.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1.pbstream)|-|-|
|추가|[`stack_master/maps/12_22_1/12_22_1.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1.png)|-|-|
|추가|[`stack_master/maps/12_22_1/12_22_1.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1.yaml)|6|0|
|추가|[`stack_master/maps/12_22_1/12_22_1_v2.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1_v2.pbstream)|-|-|
|추가|[`stack_master/maps/12_22_1/12_22_1_v2.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1_v2.png)|-|-|
|추가|[`stack_master/maps/12_22_1/12_22_1_v2.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_1/12_22_1_v2.yaml)|6|0|
|추가|[`stack_master/maps/12_22_2/12_22_2.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_2/12_22_2.pbstream)|-|-|
|추가|[`stack_master/maps/12_22_2/12_22_2.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_2/12_22_2.png)|-|-|
|추가|[`stack_master/maps/12_22_2/12_22_2.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_2/12_22_2.yaml)|6|0|
|추가|[`stack_master/maps/12_22_2/12_22_2_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_2/12_22_2_clean_preview.png)|-|-|
|추가|[`stack_master/maps/12_22_2/12_22_2_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_2/12_22_2_raw.png)|-|-|
|추가|[`stack_master/maps/12_22_3/12_22_3.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/12_22_3.pbstream)|-|-|
|추가|[`stack_master/maps/12_22_3/12_22_3.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/12_22_3.png)|-|-|
|추가|[`stack_master/maps/12_22_3/12_22_3.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/12_22_3.yaml)|6|0|
|추가|[`stack_master/maps/12_22_3/12_22_3_clean_preview.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/12_22_3_clean_preview.png)|-|-|
|추가|[`stack_master/maps/12_22_3/12_22_3_raw.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/12_22_3_raw.png)|-|-|
|추가|[`stack_master/maps/12_22_3/backup/speed_scaling.20261222_105949.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/backup/speed_scaling.20261222_105949.yaml)|11|0|
|추가|[`stack_master/maps/12_22_3/global_waypoints.json`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/global_waypoints.json)|1|0|
|추가|[`stack_master/maps/12_22_3/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/12_22_3/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/12_22_3/speed_scaling.yaml)|11|0|
|추가|[`stack_master/maps/8437/8437.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/8437/8437.pbstream)|-|-|
|추가|[`stack_master/maps/8437/8437.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/8437/8437.png)|-|-|
|추가|[`stack_master/maps/8437/8437.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/8437/8437.yaml)|6|0|
|추가|[`stack_master/maps/test_0/ot_sectors.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/test_0/ot_sectors.yaml)|11|0|
|추가|[`stack_master/maps/test_0/speed_scaling.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/test_0/speed_scaling.yaml)|11|0|
|추가|[`stack_master/maps/test_0/test_0.pbstream`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/test_0/test_0.pbstream)|-|-|
|추가|[`stack_master/maps/test_0/test_0.png`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/test_0/test_0.png)|-|-|
|추가|[`stack_master/maps/test_0/test_0.yaml`](https://github.com/msms6921/JSND/blob/8571d8630525b2ac812332c0d8b654365e1b3e47/stack_master/maps/test_0/test_0.yaml)|6|0|

## 기존 파일 3개의 전체 수정 내역

```diff
diff --git a/stack_master/launch/mapping.launch.xml b/stack_master/launch/mapping.launch.xml
index b06f698..94cc5cb 100644
--- a/stack_master/launch/mapping.launch.xml
+++ b/stack_master/launch/mapping.launch.xml
@@ -10,8 +10,9 @@
   with raceline_generator.launch.xml.
 
   While mapping the car is locked to a fixed, forward-only teleop: hold LT to roll
-  at `mapping_speed` (1.0 m/s), steer with the right stick, nothing else. Start the
-  joy driver yourself (`ros2 run joy joy_node`) - it is not launched here.
+  at `mapping_speed` (1.0 m/s), steer with the right stick, nothing else. The joy
+  driver (joy_node -> /joy) is launched here; pass launch_joy:=false if you
+  already run it elsewhere.
 
     ros2 launch stack_master mapping.launch.xml map:=YOURMAP
     ros2 launch stack_master mapping.launch.xml map:=YOURMAP mapping_speed:=1.5
@@ -24,8 +25,9 @@
        /joy_mapping (LT = drive forward, right stick = steer, nothing else), and
        the mux's full-scale joy speed is pinned to mapping_speed so LT means
        exactly that speed. Set mapping_teleop:=false to drive the raw pad at the
-       usual 4.0 m/s instead. The `joy` node is NOT started here - run it
-       yourself, e.g. `ros2 run joy joy_node`. -->
+       usual 4.0 m/s instead. The `joy` node is started below (launch_joy). -->
+  <arg name="launch_joy"     default="true"   description="Start joy_node (/joy) here; false if it already runs elsewhere"/>
+  <arg name="joy_device_id"  default="0"      description="joy_node device_id (/dev/input/jsN)"/>
   <arg name="mapping_teleop" default="true"   description="Route the pad through mapping_joy_node (fixed-speed, forward-only)"/>
   <arg name="mapping_speed"  default="1.0"    description="Speed (m/s) commanded while LT is held"/>
   <arg name="trigger_axis"   default="2"      description="Joy axis for LT (Xbox layout on the Linux joy node)"/>
@@ -51,6 +53,11 @@
     <arg name="joy_max_speed"  value="$(var mux_joy_speed)"/>
   </include>
 
+  <!-- Joystick driver -> /joy -->
+  <node pkg="joy" exec="joy_node" name="joy_node" output="screen" if="$(var launch_joy)">
+    <param name="device_id" value="$(var joy_device_id)" type="int"/>
+  </node>
+
   <!-- Fixed-speed mapping teleop: hold LT to roll forward at mapping_speed, steer
        with the right stick. Forward only, and autodrive can not be engaged. -->
   <node pkg="stack_master" exec="mapping_joy_node.py" name="mapping_joy" output="screen"
diff --git a/stack_master/launch/race.launch.xml b/stack_master/launch/race.launch.xml
index 5342540..f0ccbb1 100644
--- a/stack_master/launch/race.launch.xml
+++ b/stack_master/launch/race.launch.xml
@@ -37,6 +37,9 @@
        description="Forwarded to base_system: run lap_analyser's relocalizer node (pf only), which re-seeds the particle filter at the nearest global-waypoint pose every relocalize_every_n_laps completed laps. No-op under cartographer/kiss/sim. Pass auto_relocalize:=false to disable it entirely (e.g. while diagnosing a bad pose jump after a fast corner)."/>
   <arg name="relocalize_every_n_laps" default="3"
        description="Forwarded to base_system: completed laps between automatic pf re-seeds. Ignored when auto_relocalize:=false."/>
+  <arg name="launch_joy" default="true"
+       description="Start joy_node (/joy) on the real car (never in sim). Pass launch_joy:=false if it already runs elsewhere."/>
+  <arg name="joy_device_id" default="0" description="joy_node device_id (/dev/input/jsN)"/>
   <!-- sim -> SIM config (racecar_f110.ini + veh_dyn_info); real hardware -> CAR. Folder name == racecar_version. -->
   <let name="racecar_version" value="SIM" if="$(var sim)"/>
   <let name="racecar_version" value="CAR" unless="$(var sim)"/>
@@ -59,6 +62,13 @@
     <arg name="relocalize_every_n_laps" value="$(var relocalize_every_n_laps)"/>
   </include>
 
+  <!-- ===== Joystick driver -> /joy (real car only; simple_mux reads it for human drive / autodrive arming) ===== -->
+  <group unless="$(var sim)">
+    <node pkg="joy" exec="joy_node" name="joy_node" output="screen" if="$(var launch_joy)">
+      <param name="device_id" value="$(var joy_device_id)" type="int"/>
+    </node>
+  </group>
+
   <!-- ===== Perception: LiDAR obstacle detection (C++) + tracking (Python) =====
        detect publishes /detect/raw_obstacles (Frenet filled at the source);
        tracking reads it and publishes /tracking/obstacles_raw. tracking_merger
diff --git a/stack_master/scripts/simple_mux_node.py b/stack_master/scripts/simple_mux_node.py
index 5bf8032..d307246 100755
--- a/stack_master/scripts/simple_mux_node.py
+++ b/stack_master/scripts/simple_mux_node.py
@@ -71,6 +71,7 @@ class SimpleMuxNode(Node):
         # then overridable at runtime by the pitwall panel via ego_control_topic.
         # False = joy (physical pad on joy_topic), True = keyboard (keyboard_joy_topic).
         self.use_keyboard = p('use_keyboard')
+        self._prev_buttons = {}   # src -> (LB, RB) of the last Joy msg (toggle edges)
 
         self.create_subscription(AckermannDriveStamped, in_topic,           self._drive_cb,         10)
         self.create_subscription(Joy,                   joy_topic,          self._joy_cb,           10)
@@ -125,26 +126,37 @@ class SimpleMuxNode(Node):
     def _joy_cb(self, msg):
         # physical pad: honoured only while joy is the selected source
         if not self.use_keyboard:
-            self._handle_joy(msg)
+            self._handle_joy(msg, 'joy')
 
     def _joy_keyboard_cb(self, msg):
         # keyboard_joy_node: honoured only while keyboard is the selected source
         if self.use_keyboard:
-            self._handle_joy(msg)
-
-    def _handle_joy(self, msg):
-        use_human = msg.buttons[4] if len(msg.buttons) > 4 else False
-        use_auto  = msg.buttons[5] if len(msg.buttons) > 5 else False
+            self._handle_joy(msg, 'keyboard')
+
+    def _handle_joy(self, msg, src='joy'):
+        # TEMP (toggle): LB rising edge toggles human drive, RB rising edge -> autodrive.
+        human = bool(msg.buttons[4]) if len(msg.buttons) > 4 else False
+        auto  = bool(msg.buttons[5]) if len(msg.buttons) > 5 else False
+        prev_human, prev_auto = self._prev_buttons.get(src, (False, False))
+        self._prev_buttons[src] = (human, auto)
+
+        if human and not prev_human:
+            if self.current_host == 'humandrive':
+                self.current_host = 'idle'
+                self.get_logger().info('human drive OFF (LB)')
+            else:
+                self.current_host = 'humandrive'
+                self.get_logger().info('human drive ON (LB)')
+        elif auto and not prev_auto:
+            self.current_host = 'autodrive'
+            self.get_logger().info('autodrive ON (RB)')
 
-        if use_human:
+        if self.current_host == 'humandrive':
             drive = AckermannDriveStamped()
             drive.header.stamp = self.get_clock().now().to_msg()
             drive.drive.steering_angle = msg.axes[3] * self.max_steer if len(msg.axes) > 3 else 0.0
             drive.drive.speed          = msg.axes[1] * self.max_speed  if len(msg.axes) > 1 else 0.0
-            self.human_drive   = drive
-            self.current_host  = 'humandrive'
-        elif use_auto:
-            self.current_host = 'autodrive'
+            self.human_drive = drive
 
 
 def main(args=None):
```
