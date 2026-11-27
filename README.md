# 나선 돌기 바퀴 3D 설명 페이지

도로와 나란한 단차에 바퀴 옆면이 끼었을 때, 딥 림(높이 6.8 cm)과 타이어 옆면에 이어 만든 나선 돌기가 단차 모서리를 물고 바퀴를 단차 위로 들어 올리는 과정을 보여 주는 인터랙티브 3D 페이지입니다.

**보기:** https://id4erich.github.io/spiral-wheel/ (카드 화면: `?layout=figure`)

- 재생, 정지, 단계 이동이 되고, 아래 차트를 드래그하면 과정을 앞뒤로 볼 수 있습니다. 카메라는 드래그로 돌립니다.
- 숫자는 설명을 위해 단순화했습니다 (바퀴 반지름 34 cm, 단차 4.8 cm, 나선 간격 9.5 cm).
- 로컬 실행: `python3 serve.py 9081` 후 http://localhost:9081/

[Inkworks](https://github.com/Moh4696/inkworks-skill) 키트(MIT, `LICENSE-inkworks`)와 three.js(MIT, `vendor/three/LICENSE`)를 사용합니다.
