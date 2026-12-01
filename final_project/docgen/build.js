const fs = require("fs");
const path = require("path");
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell,
  WidthType, ShadingType, AlignmentType, HeadingLevel, LevelFormat, BorderStyle,
  PageNumber, Footer,
} = require("docx");

const ROOT = "C:/01_code/협동로봇실습/final_project";
const OUT = path.join(ROOT, "기획안_02.docx");
const FONT = "Malgun Gothic";
const W = 9026; // A4 본문 폭 (DXA, 여백 1in)

const p = (text, opts = {}) => new Paragraph({
  spacing: { after: 120, line: 300 },
  ...opts,
  children: (Array.isArray(text) ? text : [text]).map(t =>
    typeof t === "string" ? new TextRun({ text: t, font: FONT, size: 21 }) : t),
});
const b = (text) => new TextRun({ text, font: FONT, size: 21 });
const h1 = (text) => new Paragraph({ heading: HeadingLevel.HEADING_1, children: [new TextRun({ text })] });
const h2 = (text) => new Paragraph({ heading: HeadingLevel.HEADING_2, children: [new TextRun({ text })] });
const bullet = (text) => new Paragraph({
  numbering: { reference: "bul", level: 0 }, spacing: { after: 60, line: 290 },
  children: (Array.isArray(text) ? text : [text]).map(t =>
    typeof t === "string" ? new TextRun({ text: t, font: FONT, size: 21 }) : t),
});
const step = (ref, text) => new Paragraph({
  numbering: { reference: ref, level: 0 }, spacing: { after: 60, line: 290 },
  children: [new TextRun({ text, font: FONT, size: 21 })],
});

const border = { style: BorderStyle.SINGLE, size: 4, color: "999999" };
const borders = { top: border, bottom: border, left: border, right: border };
function table(headers, rows, ratios) {
  const total = ratios.reduce((a, c) => a + c, 0);
  const widths = ratios.map(r => Math.floor(W * r / total));
  widths[widths.length - 1] += W - widths.reduce((a, c) => a + c, 0);
  const cell = (text, i, head) => new TableCell({
    borders, width: { size: widths[i], type: WidthType.DXA },
    shading: head ? { fill: "EDEDED", type: ShadingType.CLEAR, color: "auto" } : undefined,
    margins: { top: 60, bottom: 60, left: 100, right: 100 },
    children: String(text).split("|").map(line => new Paragraph({
      spacing: { after: 0, line: 270 },
      children: [new TextRun({ text: line, font: FONT, size: 19, bold: head, color: "000000" })],
    })),
  });
  return new Table({
    width: { size: W, type: WidthType.DXA }, columnWidths: widths,
    rows: [
      new TableRow({ tableHeader: true, children: headers.map((t, i) => cell(t, i, true)) }),
      ...rows.map(r => new TableRow({ children: r.map((t, i) => cell(t, i, false)) })),
    ],
  });
}
const gap = () => new Paragraph({ spacing: { after: 120 }, children: [] });

function figure(file, pxW, pxH, caption, width = 600) {
  const height = Math.round(pxH * width / pxW);
  return [
    new Paragraph({
      alignment: AlignmentType.CENTER, spacing: { before: 120, after: 60 }, keepNext: true,
      children: [new ImageRun({ type: "png", data: fs.readFileSync(path.join(ROOT, file)),
        transformation: { width, height }, altText: { title: caption, description: caption, name: caption } })],
    }),
    new Paragraph({
      alignment: AlignmentType.CENTER, spacing: { after: 200 },
      children: [new TextRun({ text: caption, font: FONT, size: 18, color: "5B6B7A" })],
    }),
  ];
}

const body = [
  new Paragraph({ heading: HeadingLevel.TITLE, children: [new TextRun({ text: "편의점 진열대 자동 보충 협동로봇 기획안" })] }),
  p([new TextRun({ text: "v2 · 판매 연동 재고 관리, 고객·사장 PC 분리, 사람 감지 안전 연동, 표준 진열 케이스", font: FONT, size: 21 })]),
  p("고객이 키오스크에서 상품을 결제하면 재고 관리 시스템에 바로 반영되고, 협동로봇이 재고 박스에서 같은 상품을 꺼내 빈 칸을 채운다. 로봇은 손목 카메라로 진열대를 순찰해 잘못 놓인 상품도 원래 칸으로 옮긴다. 고객이 매대 앞에 있으면 로봇은 대기하고, 고객이 떠난 뒤 보충을 시작한다."),
  ...figure("images/demo_customer_view.png", 1376, 768, "그림 1. 고객 시점 콘셉트 이미지 (생성형 AI로 제작)", 500),

  h1("1. 기획 배경과 목표"),
  p("편의점 진열대는 판매로 빈 칸이 생기고, 고객이 상품을 다른 칸에 두는 일이 반복된다. 본 프로젝트는 판매 기록과 진열 상태를 연결해, 사람이 매대를 확인하지 않아도 보충과 정리가 이루어지는 과정을 소형 실험 환경에서 구현한다."),
  bullet([b("판매 연동 보충: "), new TextRun({ text: "결제 → 재고 DB 반영 → 빈 칸을 재고 박스에서 채움", font: FONT, size: 21 })]),
  bullet([b("순찰 기반 정리: "), new TextRun({ text: "손목 카메라로 칸을 확인해 오배치 상품을 원래 칸으로 옮김", font: FONT, size: 21 })]),
  bullet([b("사람 감지 안전 연동: "), new TextRun({ text: "고객이 있으면 대기, 떠나면 자동 보충", font: FONT, size: 21 })]),
  bullet([b("표준 진열 케이스: "), new TextRun({ text: "상품 모양과 관계없이 같은 손잡이를 같은 동작으로 잡음", font: FONT, size: 21 })]),

  h1("2. 기획안_01 대비 변경 사항"),
  table(["항목", "기획안_01", "기획안_02"], [
    ["빈 칸이 생기는 이유", "정의 없음", "고객 결제(판매)로 생김"],
    ["진열 상태 확인", "고정 카메라", "재고 DB + 손목 카메라 순찰"],
    ["PC 구성", "Main PC 1대", "고객용 PC(키오스크) + 사장용 PC(관리·로봇 제어)"],
    ["재고 보관", "Stock tray", "테이블 위 재고 박스 4개, 케이스를 눕혀 마커가 위를 향함"],
    ["상품 형태", "상품을 직접 잡음", "표준 진열 케이스에 고정, 케이스째 판매"],
    ["안전", "소프트웨어 ABORT", "사람 감지 → 대기, 로봇 내장 Modbus로 안전 신호"],
    ["퀴즈 1~5 기능", "탭으로 유지", "제외 (요구사항 아님 확인)"],
    ["기록", "measurement.csv, shelf_log.csv", "store.db (sqlite3) 하나로 통합"],
  ], [2, 3, 4]),
  gap(),

  h1("3. 시스템 구성"),
  h2("3.1 장비"),
  table(["장비", "역할", "비고"], [
    ["고객용 PC", "키오스크 결제, 사람 감지", "Wi-Fi, 웹캠 1대 (스캔 영역 + 매대 앞)"],
    ["사장용 PC", "재고 DB, 작업 계획, 로봇 제어, 관리 화면", "유선(로봇망 192.168.137.x) + Wi-Fi"],
    ["두산 협동로봇", "보충, 순찰, 원위치 정리", "192.168.137.100, 그리퍼 + 손목 카메라"],
    ["진열대", "2×2 양면 개방, 칸당 케이스 1개", "앞 = 고객, 뒤 = 로봇, 칸 바닥에 칸 마커"],
    ["재고 박스", "테이블 위 4개, 케이스 눕혀 보관", "마커가 위를 향함"],
    ["Drop zone", "맞바뀐 상품을 잠시 두는 곳", "순찰 위치 1개 추가"],
  ], [2, 4, 4]),
  gap(),
  h2("3.2 소프트웨어 모듈"),
  table(["위치", "모듈", "역할"], [
    ["고객용 PC|kiosk.py", "Kiosk UI", "장바구니, 결제, 사장용 PC 연결"],
    ["", "Checkout Scanner", "케이스 뒷면 마커로 상품 ID 인식, 중복 스캔 방지"],
    ["", "Presence Detector", "MediaPipe Pose로 키오스크·매대 앞 사람 감지"],
    ["사장용 PC|owner_ui.py", "Store Server (TCP 21000)", "결제(SALE), 사람 감지(PERSON) 수신"],
    ["", "store.db (sqlite3)", "상품, 재고, 판매, 로봇 작업 기록"],
    ["", "Task Planner", "보충 대기 목록, 순찰 결과로 작업 생성, 사람 없을 때만 실행"],
    ["", "Wrist Vision", "박스: 위에서 마커 ID로 케이스 선택|매대: 칸 확인, 위치 보정 dx·dy·dz"],
    ["", "RobotLink (TCP 20000)", "로봇 명령 전송과 응답 수신"],
    ["", "Safety Link", "Modbus TCP로 로봇 레지스터에 사람 감지 값 기록"],
    ["", "Owner UI", "진열·여분·전체 재고, 판매, 매출, 칸 상태, 순찰·보충·자동 모드"],
    ["로봇 제어기", "Task Executor (main.drl)", "LOOK·MOVE 실행, 칸 S1~S4·박스·ZONE 티칭 위치"],
    ["", "Safety Monitor (DRL 스레드)", "Modbus 레지스터 감시 → 정지·감속"],
  ], [2, 3, 5]),
  gap(),
  p("고객용 PC는 로봇과 직접 통신하지 않는다. 로봇 명령은 로봇망에 유선으로 연결된 사장용 PC만 보낸다. 점선 틀은 하나의 실행 프로세스이고, 굵은 실선은 프로세스·장치 사이 통신, 점선은 프로세스 안의 호출이다. 빨간 선은 명령 통신과 분리된 안전 신호 경로다."),
  ...figure("architecture_v2.png", 2000, 1635, "그림 2. 시스템 구조도 (원본: architecture_v2.drawio)", 540),

  h2("3.3 현장 배치"),
  p("로봇은 테이블 한쪽 끝 가운데에 고정되어 있어, 로봇 앞쪽 테이블 면을 재고 박스 자리로 쓰고 반대쪽 끝에 진열대를 붙인다. 고객은 진열대 앞, 로봇은 진열대 뒤에서 작업하므로 두 공간이 진열대를 경계로 나뉜다."),
  ...figure("layout_top_view.png", 1080, 760, "그림 3. 위에서 본 현장 배치 (축척 아님)", 360),

  h1("4. 운영 시나리오"),
  ...figure("images/demo_robot_view.png", 1200, 896, "그림 4. 로봇 시점 콘셉트 이미지 (생성형 AI로 제작, 관리 PC 화면 내용은 예시)", 430),
  h2("4.1 판매와 보충"),
  step("s1", "고객이 매대에서 케이스를 꺼내 키오스크 웹캠에 뒷면 마커를 보여 준다."),
  step("s1", "고객용 PC가 상품 ID를 인식해 결제하고 SALE 메시지를 사장용 PC로 보낸다."),
  step("s1", "사장용 PC가 진열 수량을 1 줄이고 해당 칸을 보충 대기 목록에 넣는다."),
  step("s1", "고객이 떠나 사람이 일정 시간(3~5초) 감지되지 않으면 보충을 시작한다."),
  step("s1", "로봇이 박스 위에서 마커로 같은 상품 케이스를 찾아 잡고, 90° 돌려 빈 칸에 뒤쪽에서 넣는다."),
  step("s1", "칸에 넣기 직전 손목 카메라로 칸이 실제로 비어 있는지 확인한다."),
  h2("4.2 순찰과 원위치 정리"),
  p("로봇이 칸 S1~S4와 Drop zone 앞으로 차례로 이동해(LOOK) 손목 카메라로 상태를 확인한다. 칸당 케이스가 1개라 한 번에 판단할 수 있다."),
  table(["순찰 결과", "처리"], [
    ["칸 바닥 마커가 보임", "빈 칸 → 보충 대상"],
    ["케이스 마커 ID = 칸 번호", "정상"],
    ["케이스 마커 ID ≠ 칸 번호, 원래 칸이 빔", "원래 칸으로 이동"],
    ["원래 칸이 이미 차 있음", "재고 박스로 반납, 여분 재고 +1"],
    ["두 상품이 서로 칸이 바뀜", "하나를 Drop zone에 잠시 둠 → 다른 하나 이동 → 다시 가져옴"],
    ["DB에는 있는데 칸이 빔", "수량 정정, 사장 화면에 미결제 의심 표시"],
  ], [4, 5]),
  gap(),
  h2("4.3 안전 연동"),
  bullet("고객용 PC 웹캠이 키오스크와 매대 앞을 함께 보도록 배치한다."),
  bullet("사람이 감지되면 진행 중인 단계만 마치고 대기 자세로 가며, 이후 명령을 보류한다."),
  bullet("사람 감지 값은 Task Planner를 거치지 않고 Safety Link → 로봇 Modbus 레지스터로 바로 전달한다. DRL 감시 스레드가 값을 읽어 정지·감속한다."),
  bullet("고객용 PC의 신호가 3초 동안 오지 않으면 사람이 있는 것으로 보고 멈춘다."),
  bullet("이 기능은 편의 기능이며, 실제 안전은 로봇의 충돌 감지와 비상정지 장치가 담당한다."),

  h1("5. 진열 케이스와 현장 구성"),
  h2("5.1 진열 케이스"),
  p("상품 모양과 관계없이 로봇이 같은 동작으로 잡도록, 모든 상품을 같은 케이스에 고정한다. 고객은 케이스째 가져가 결제한다."),
  ...figure("case_model_preview.png", 980, 560, "그림 5. 진열 케이스 러프 3D 모델 (case_model.stl). 과자, 벨크로 끈, 마커는 그림 표시용", 450),
  table(["부위", "설계", "임시 치수 (mm)"], [
    ["바닥판 + 뒤판", "과자를 뒤판에 세워 둠", "폭 130, 깊이 100, 높이 200, 두께 4"],
    ["삼각 옆판 (좌우)", "넘어짐 방지, 벨크로 끈 관통 구멍", "높이 185, 바닥 길이 80"],
    ["벨크로 구멍", "뒤판에 붙여 위아래 2쌍, 끈이 과자를 감싸고 뒤판 뒤에서 맞물림", "높이 50~75, 125~150 / 폭 6"],
    ["정사각 손잡이", "뒤판에서 로봇 쪽으로 돌출, 끝면에 ArUco 마커", "끝면 40×40, 돌출 30, 높이 80~120, 마커 30×30"],
  ], [2, 5, 3]),
  gap(),
  p("손잡이 높이는 벨크로 구멍과 겹치지 않게 정해, 그리퍼가 끈에 걸리지 않는다. 치수는 case_model.py 상단 값만 바꾸면 STL이 다시 만들어진다."),
  h2("5.2 진열대"),
  bullet("2×2 칸, 앞뒤 모두 개방. 고객은 앞에서, 로봇은 뒤에서 접근한다."),
  bullet("칸 바닥 가운데에 칸 마커를 붙인다. 케이스가 있으면 가려지고, 비면 보인다."),
  h2("5.3 재고 박스"),
  bullet("로봇 앞쪽 테이블 면에 4개를 두고, 케이스를 뒷판이 위로 오게 눕혀 보관한다. 손잡이와 마커가 위를 향한다."),
  bullet("손목 카메라가 위에서 마커 ID를 읽어 필요한 상품을 고른다. 자리나 상품 순서가 어긋나도 된다."),
  bullet("손잡이를 위에서 잡고 들어 올리며 90° 돌리면 케이스가 서고 손잡이가 수평이 되어, 매대에 뒤쪽에서 넣을 수 있다."),
  h2("5.4 마커 규격"),
  table(["대상", "ID", "부착 위치"], [
    ["상품 케이스 (4종)", "0~3 (= 원래 칸 번호)", "손잡이 끝면"],
    ["칸 S1~S4", "100~103", "칸 바닥 가운데"],
  ], [3, 3, 3]),
  gap(),
  p("ArUco DICT_4X4_50을 사용하고, 인쇄용 마커는 OpenCV cv2.aruco로 생성한다. 손잡이 끝면 40×40mm에 마커 검은 부분 30×30mm를 붙이고, 둘레 5mm는 인식에 필요한 흰 여백으로 둔다."),

  h1("6. 통신과 데이터"),
  h2("6.1 메시지"),
  table(["구간", "메시지", "용도"], [
    ["고객용 → 사장용 (TCP 21000)", "SALE,주문ID,상품ID,수량", "결제 반영. 응답 OK / OUT_OF_STOCK. 주문ID로 중복 반영 방지"],
    ["고객용 → 사장용 (TCP 21000)", "PERSON,0 또는 1 (1초마다)", "사람 감지. 3초 동안 없으면 사람 있음으로 처리"],
    ["사장용 → 로봇 (TCP 20000)", "LOOK,칸 / MOVE,출발,목적", "순찰 위치 이동 / 케이스 이동"],
    ["사장용 → 로봇 (TCP 20000)", "OFFSET,dx,dy,dz / ABORT", "위치 보정값 / AT 직후에만 이번 작업 취소"],
    ["로봇 → 사장용 (TCP 20000)", "AT,위치 / POS,… / done / error,원인", "도착 보고, 현재 좌표, 완료, 오류"],
    ["사장용 → 로봇 (Modbus TCP 502)", "사람 감지 레지스터", "명령 통신과 분리된 안전 신호"],
  ], [3, 3, 4]),
  gap(),
  p("DRL은 명령 하나를 끝까지 실행한 뒤 다음 메시지를 읽으므로, 이동 중 정지는 ABORT가 아니라 Modbus 안전 신호와 비상정지로 처리한다."),
  h2("6.2 재고 데이터"),
  table(["사건", "진열 수량", "여분 수량"], [
    ["결제", "−1", ""],
    ["보충 (박스 → 칸)", "+1", "−1"],
    ["원위치 이동", "변화 없음", ""],
    ["박스로 반납", "−1", "+1"],
    ["시연 후 재고 입고 (사장 화면 버튼)", "", "+n"],
  ], [5, 2, 2]),
  gap(),
  p("store.db는 products(ID, 이름, 가격, 지정 칸), inventory(칸별 진열 수량, 박스별 여분 수량), sales(주문ID, 시각, 상품, 수량, 금액), robot_log(작업, 출발, 목적, 결과, 보정값) 테이블로 구성한다. 칸 상태 코드는 0 빈칸, 1 정상, 2 오배치, 3 인식 불가로 정한다."),

  h1("7. 예외 처리"),
  table(["상황", "처리"], [
    ["박스에서 필요한 상품 마커를 못 찾음", "재고 없음으로 기록, 사장 화면에 표시"],
    ["넣으려는 칸이 이미 차 있음", "삽입 중단, 칸 상태를 다시 확인"],
    ["위치 보정값이 허용 범위(예: ±30mm)를 넘음", "접근 중단 후 다시 인식"],
    ["결제 메시지 재전송", "같은 주문ID는 한 번만 반영"],
    ["고객용 PC 연결 끊김", "사람 있음으로 처리해 로봇 대기"],
    ["로봇 error 응답 또는 연결 끊김", "후속 명령 중단, 원인 표시, DART에서 확인 후 재실행"],
    ["순찰 중 인식 불가", "다시 촬영, 그래도 안 되면 해당 칸을 인식 불가로 표시"],
  ], [4, 5]),
  gap(),

  h1("8. 검증 계획"),
  table(["시나리오", "확인 내용"], [
    ["결제 1건", "DB 진열 수량 −1, 사람이 떠난 뒤 같은 상품으로 보충"],
    ["고객이 매대 앞에 서 있음", "보충이 시작되지 않고, 떠난 뒤 시작"],
    ["보충 중 사람 등장", "단계 사이에서 대기 자세로 이동, Modbus 신호로 감속·정지"],
    ["오배치 1건, 맞바뀜 1건", "순찰로 찾아 원래 칸 복귀, Drop zone 임시 사용"],
    ["결제 없이 가져감", "순찰에서 빈 칸 발견, 미결제 의심 표시"],
    ["재고 소진", "보충 대신 재고 없음 표시"],
  ], [4, 6]),
  gap(),
  p("박스 집기 성공률, 칸 삽입 성공률, 순찰 판정 정확도, 결제부터 보충 완료까지 걸린 시간을 반복 시험으로 측정하고, 시험 횟수와 성공·실패 건수를 함께 보고한다."),

  h1("9. 남은 결정 사항"),
  table(["항목", "필요한 정보 또는 시험"], [
    ["손잡이 치수와 모서리 깎기", "그리퍼 손가락 폭, 최대 열림"],
    ["로봇 작업 반경", "진열대 뒤쪽 4칸과 재고 박스 4곳에 모두 닿는지 실측"],
    ["Modbus 안전 신호", "DRL에서 레지스터 읽기 함수와 스레드 정지 동작 시험"],
    ["상품 4종과 가격", "DB 초기값"],
    ["결제 포트 번호", "21000 임시 지정"],
  ], [4, 6]),
  gap(),

  h1("10. 산출물"),
  bullet("PC 소스 코드: kiosk.py, owner_ui.py, 비전·통신 모듈"),
  bullet("로봇 코드: main.drl, 티칭 위치 목록"),
  bullet("진열 케이스 모델: case_model.stl, case_model.py"),
  bullet("시스템 구조도: architecture_v2.drawio"),
  bullet("통신·DB 정의서, 시험 기록, 시연 영상, 발표 자료"),
];

const doc = new Document({
  creator: "협동로봇실습 팀",
  title: "편의점 진열대 자동 보충 협동로봇 기획안 v2",
  styles: {
    default: { document: { run: { font: FONT, size: 21 } } },
    paragraphStyles: [
      { id: "Title", name: "Title", basedOn: "Normal", run: { font: FONT, size: 36, bold: true, color: "222222" },
        paragraph: { spacing: { before: 0, after: 120 }, keepNext: true } },
      { id: "Heading1", name: "Heading 1", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 28, bold: true, color: "222222" },
        paragraph: { spacing: { before: 360, after: 140 }, keepNext: true, outlineLevel: 0 } },
      { id: "Heading2", name: "Heading 2", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 23, bold: true, color: "222222" },
        paragraph: { spacing: { before: 220, after: 100 }, keepNext: true, outlineLevel: 1 } },
    ],
  },
  numbering: {
    config: [
      { reference: "bul", levels: [{ level: 0, format: LevelFormat.BULLET, text: "•", alignment: AlignmentType.LEFT,
        style: { paragraph: { indent: { left: 400, hanging: 260 } } } }] },
      { reference: "s1", levels: [{ level: 0, format: LevelFormat.DECIMAL, text: "%1.", alignment: AlignmentType.LEFT,
        style: { paragraph: { indent: { left: 400, hanging: 300 } } } }] },
    ],
  },
  sections: [{
    properties: { page: { size: { width: 11906, height: 16838 }, margin: { top: 1440, right: 1440, bottom: 1440, left: 1440 } } },
    footers: { default: new Footer({ children: [new Paragraph({ alignment: AlignmentType.CENTER,
      children: [new TextRun({ children: [PageNumber.CURRENT], font: FONT, size: 18, color: "8A96A3" })] })] }) },
    children: body,
  }],
});

Packer.toBuffer(doc).then(buf => { fs.writeFileSync(OUT, buf); console.log("written", OUT, buf.length); });
