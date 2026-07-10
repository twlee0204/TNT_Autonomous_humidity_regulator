# 🤖 TNT 자율주행 로봇 제습/가습기 (Autonomous Humidity Regulator)

![ROS2](https://img.shields.io/badge/ros2-humble-blue?logo=ros)
![Python](https://img.shields.io/badge/python-3670A0?style=flat&logo=python&logoColor=ffdd54)
![Linux](https://img.shields.io/badge/Linux-FCC624?logo=linux&logoColor=black)

 **2025 창의적 종합설계 경진대회 중소기업중앙회장상 수상작 🏆** **TNT 팀**이 개발한 ROS2 기반 자율주행 로봇 제습 및 가습기 프로젝트입니다.

**1. 상장**
<table border="0" cellspacing="0" cellpadding="0" align="center">
  <tr>
    <td align="center" width="45%">
      <img src="./images/2025 창의적 종합설계 경진대회 본선 특별상 (중소기업중앙회장상).jpg" width="100%" alt="상장 1">
      <p><i>2025 창의적 종합설계 경진대회 본선 특별상 (중소기업중앙회장상)</i></p>
    </td>
    <td width="5%"></td> <td align="center" width="45%">
      <img src="./images/E2 프로젝트 쇼츠 공모전 금상 (공학교육혁신협의회장상).jpg" width="100%" alt="상장 2">
      <p><i>E2 프로젝트 쇼츠 공모전 금상 (공학교육혁신위원회장상)</i></p>
    </td>
  </tr>
</table>


**2. 🔗 [졸업논문 링크](./4조_졸업%20작품_종합%20설계%20보고서_결과보고서(졸작_졸업%20논문).pdf)**

---

## 📝 프로젝트 소개
자율주행 기술을 활용하여 공간 내의 습도를 스스로 조절하는 스마트 로봇입니다. 
지정된 맵(Map) 내부를 스스로 탐색(SLAM)하고, 목표 지점까지 장애물을 회피하며 이동(Navigation2)하여 쾌적한 실내 환경을 유지합니다. Linux 환경에서 ROS2를 기반으로 구동되며, 카토그래퍼(Cartographer)를 이용한 정밀한 맵핑과 자율주행 알고리즘이 적용되어 있습니다.

> 💡 **아래 썸네일을 클릭하면 유튜브 영상 링크로 이동합니다.**

### 1. 전체 기능 소개 및 시연 영상(Youtube 링크)
[![전체 기능 소개](https://img.youtube.com/vi/my3fY1go_iw/0.jpg)](https://www.youtube.com/watch?v=my3fY1go_iw)

### 2. 발표 영상(Youtube 링크)
[![발표 영상](https://img.youtube.com/vi/Mo5u5rhOEuI/0.jpg)](https://www.youtube.com/watch?v=Mo5u5rhOEuI)

---

## 🎥 시연 영상 (Demo Videos)

> 💡 **아래 썸네일을 클릭하면 유튜브 영상 링크로 이동합니다.**


### 1. 지도 작성(라이다 SLAM) 시연(Youtube 링크)
[![지도 작성 시연](https://img.youtube.com/vi/lFZGyUxO9U8/0.jpg)](https://youtu.be/lFZGyUxO9U8)

### 2. 자율주행(라이다 SLAM) 시연(Youtube 링크)
[![자율주행 시연](https://img.youtube.com/vi/GwAwgBmzv30/0.jpg)](https://www.youtube.com/watch?v=GwAwgBmzv30)

### 3. 가습 동작 시연(Youtube 링크)
[![가습 시연](https://img.youtube.com/vi/wCO404_zNRY/0.jpg)](https://youtube.com/shorts/wCO404_zNRY?si=gkYIx29ZySxtCJOZ)

---

## 🛠 주요 기능 (Key Features)
* **2D SLAM 및 맵핑:** `cartographer.lua`를 활용하여 실내 공간의 맵(`mapfinal.pgm`, `mapfinal.yaml`)을 스캔 및 생성
* **자율 주행 (Autonomous Navigation):** `nav2.yaml` 설정값을 바탕으로 최적의 경로를 탐색하고 장애물을 회피
* **로봇 하드웨어 제어:** `ros2_fix.py` 및 `commu_test.py`를 통한 메인 주행 제어 및 시리얼/무선 통신 구동
* **기구학 및 모델링:** `tnt2.urdf.xacro`를 이용한 로봇 물리 모델링, `ktheta.py`와 `measure_linear.py`를 활용한 가상/현실 사이의 선속도 및 기구학 차이 테스트 및 보정 
* **IMU-less 주행 모드 지원:** IMU 센서 없이도 안정적인 동작을 할 수 있도록 최적화된 실행 시퀀스 제공

---

## 💻 기술 스택 (Tech Stack)
* **OS:** Linux (Ubuntu 22.04)
* **Middleware:** ROS2 Humble
* **Language:** Python, Lua
* **Algorithm/Tool:** Cartographer, Navigation2, URDF
* **Communication:** RS485, TCP/UDP

---
## 📂 파일 구조 (File Structure)

| 파일 / 폴더명 | 설명 |
| :--- | :--- |
| 📜 **README.md** | 프로젝트 개요 (현재 파일) |
| 📜 **cartographer.lua** | Cartographer SLAM 파라미터 튜닝 파일 |
| 📜 **nav2.yaml** | Navigation2 (Nav2) 파라미터 튜닝 파일 |
| 📜 **ros2_fix.py** | 메인 ROS2 주행 제어 및 통합 노드 |
| 📜 **commu_test.py** | 하드웨어 통신 테스트 스크립트 |
| 📜 **ktheta.py** | 로봇 방향(Theta) 및 기구학 측정/테스트 스크립트 |
| 📜 **measure_linear.py** | 선속도 및 오도메트리 측정/테스트 스크립트 |
| 📜 **tnt2.urdf.xacro** | 로봇 URDF 모델링 파일 |
| 📜 **mapfinal.pgm** | 완성된 2D 환경 맵 이미지(원본) |
| 📜 **mapfinal.yaml** | 2D 환경 맵 메타데이터 |
| 📜 **mapfinal.png** | 완성된 2D 환경 맵 이미지(캡처) |
| 📜 **실행순서(IMU없이).odt** | IMU 없이 로봇을 구동하기 위한 가이드 문서 |

---

## 🏗️ 시스템 아키텍처

### 1. 제어 알고리즘 블록도
사용자의 환경 데이터를 기반으로 수동/자동 모드를 판별하고, 목표 구역 이동 및 습도 센싱을 통해 제습기/가습기 구동을 유기적으로 제어하는 메인 시퀀스 알고리즘입니다.

![제어알고리즘](./images/제어흐름도.png)

### 2. 마이크로프로세서 회로도
메인 연산 장치(SBC)와 주변 센서(라이다, 습도 센서 등) 및 구동부(모터 드라이버, 제습/가습 모듈) 간의 하드웨어 인터페이스 및 전원 분배 구조를 설계한 회로도입니다

![쇼츠공모전 상장](./images/마이크로프로세서%20회로도.png)   ![쇼츠공모전 상장](./images/아두이노%20회로도.png)
