# 장면 자산

이 폴더는 실행기가 직접 읽는 두 USD 장면과 관련 파일을 보관합니다.

| 경로 | 출처·용도 |
| --- | --- |
| `robot/h2017.usd` | Doosan Robotics `doosan-robot2` 커밋 `6c5f3ba622bfa9d6f9cffebf21fa44f57db55b48`의 단독 H2017 장면 |
| `warehouse/warehouse_initial.usdc` | `graph-as-policy` 창고 delivery `full_13`의 H1 창고 장면 |
| `warehouse/textures/` | 창고 USD가 상대 경로로 참조하는 텍스처 12개 |
| `warehouse/robot_control.py`, `warehouse/h2017.urdf` | 창고 중력 보정 코드와 해당 로봇 모델. 코드의 URDF 경로를 이 폴더에 맞게 변경 |

원본 delivery의 평가·검증 산출물은 실행에 필요하지 않아 포함하지 않았습니다. 단독 H2017 USD가 사용하는 `OmniPBR.mdl`은 Isaac Sim의 MDL 자산입니다.

Doosan 자산 고지는 `DOOSAN_LICENSE.txt`, 텍스처 고지는 `TEXTURE_LICENSE.txt`, 창고 소스 고지는 `WAREHOUSE_SOURCE_LICENSE.txt`에 있습니다.
