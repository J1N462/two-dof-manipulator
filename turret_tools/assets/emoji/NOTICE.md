# 그림 출처

## fire.png — 불 모형 그림 (저장소에 없음)

- fire.png = AI로 생성한 불 그림(봉진아). **저장소에 포함하지 않음.**
  각자 `assets/emoji/fire.png`로 넣을 것 (배경이 투명한 RGBA PNG).
- 이 그림을 인쇄해서 판에 붙인 것이 시연용 불 모형이다. 12·13번 도구가 이 경로를 기본으로 쓴다.
- 이 그림으로 만든 파일(인쇄 PDF `prints/fire_target_*.pdf`, Gazebo 텍스처 `fire_board.png`)도 저장소에 올리지 않는다.

## fire_noto.png, negatives/ — Noto Emoji

- 출처: Noto Emoji (Google), https://github.com/googlefonts/noto-emoji — `2D/png/512/` 폴더의 PNG
- fire_noto.png = U+1F525 🔥. 예전에 불 모형으로 쓰던 그림. 지금은 참고용이며 학습에는 쓰지 않는다.
  (fire.png가 없을 때 tests/test_tools.py가 대신 시험하는 데에만 쓴다)
- negatives/ = 불과 헷갈릴 만한 빨간·주황 이모티콘 (사과, 고추, 딸기, 풍선, 정지 표지, 장미, 소화기, 경광등).
  학습 때 '불이 아닌 것'으로 섞어서 오탐을 줄이는 데 씀. 인쇄해서 실제 현장 음성 사진에도 쓸 수 있음
  (`prints/negatives_*.pdf`).

라이선스 (Noto 그림에만 해당)
- noto-emoji 저장소 README: "Tools and most image resources are under the Apache license, version 2.0",
  폰트 파일은 SIL Open Font License 1.1.
- 같은 저장소 루트의 LICENSE 파일을 받아 보니 OFL 1.1 본문이었다 (2026-11-24 확인, LICENSE-noto-emoji.txt).
  README 설명과 파일이 달라서 둘 다 적어 둔다. 두 라이선스 모두 출처를 밝히면 재배포·수정이 허용된다.
- 저장소에 Noto 그림이나 그것으로 만든 데이터를 올릴 때는 이 NOTICE.md를 함께 두고 출처를 적는다.
