"""기획안 v3 생성

  python3 build_v3.py [--pdf]
"""
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

ROOT = Path(__file__).resolve().parent.parent
OUT = Path(os.environ.get('DOC_OUT', ROOT / '기획안_03.docx'))
FONT = os.environ.get('DOC_FONT', 'Malgun Gothic')
BODY_W_CM = 16.0

doc = Document()


def font(run, size=10.5, bold=False, color=None, italic=False):
    run.font.name = FONT
    run._element.get_or_add_rPr().get_or_add_rFonts().set(qn('w:eastAsia'), FONT)
    run.font.size = Pt(size)
    run.bold = bold
    run.italic = italic
    if color:
        run.font.color.rgb = RGBColor.from_string(color)
    return run


def p(*parts, after=6, align=None, style=None):
    para = doc.add_paragraph(style=style)
    para.paragraph_format.space_after = Pt(after)
    para.paragraph_format.line_spacing = 1.25
    if align:
        para.alignment = align
    for part in parts:
        if isinstance(part, tuple):
            font(para.add_run(part[0]), bold=True)
            font(para.add_run(part[1]))
        else:
            font(para.add_run(part))
    return para


def bullet(*parts):
    para = p(*parts, after=3, style='List Bullet')
    return para


def step(text):
    return p(text, after=3, style='List Number')


def h1(text):
    para = doc.add_heading(level=1)
    font(para.add_run(text), size=14, bold=True, color='222222')
    para.paragraph_format.space_before = Pt(18)
    para.paragraph_format.space_after = Pt(7)
    return para


def h2(text):
    para = doc.add_heading(level=2)
    font(para.add_run(text), size=11.5, bold=True, color='222222')
    para.paragraph_format.space_before = Pt(11)
    para.paragraph_format.space_after = Pt(5)
    return para


def shade(cell, fill):
    tcPr = cell._element.get_or_add_tcPr()
    shd = OxmlElement('w:shd')
    shd.set(qn('w:val'), 'clear')
    shd.set(qn('w:color'), 'auto')
    shd.set(qn('w:fill'), fill)
    tcPr.append(shd)


def table(headers, rows, ratios):
    t = doc.add_table(rows=1, cols=len(headers))
    t.style = 'Table Grid'
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    total = sum(ratios)
    widths = [Cm(BODY_W_CM * r / total) for r in ratios]
    for col, w in zip(t._tbl.tblGrid.findall(qn('w:gridCol')), widths):
        col.set(qn('w:w'), str(int(w.twips)))
    tblPr = t._tbl.tblPr
    tw = OxmlElement('w:tblW')
    tw.set(qn('w:w'), str(int(Cm(BODY_W_CM).twips)))
    tw.set(qn('w:type'), 'dxa')
    for old in tblPr.findall(qn('w:tblW')):
        tblPr.remove(old)
    tblPr.append(tw)

    def fill(cell, text, head, width):
        cell.width = width
        cell.paragraphs[0].text = ''
        for k, line in enumerate(str(text).split('|')):
            para = cell.paragraphs[0] if k == 0 else cell.add_paragraph()
            para.paragraph_format.space_after = Pt(0)
            para.paragraph_format.line_spacing = 1.1
            font(para.add_run(line), size=9.5, bold=head, color='000000')
        if head:
            shade(cell, 'EDEDED')
    for i, h in enumerate(headers):
        fill(t.rows[0].cells[i], h, True, widths[i])
    tr = t.rows[0]._tr.get_or_add_trPr()
    rh = OxmlElement('w:tblHeader')
    rh.set(qn('w:val'), 'true')
    tr.append(rh)
    for r in rows:
        cells = t.add_row().cells
        for i, v in enumerate(r):
            fill(cells[i], v, False, widths[i])
    doc.add_paragraph().paragraph_format.space_after = Pt(4)
    return t


def figure(file, caption, width_cm):
    para = doc.add_paragraph()
    para.alignment = WD_ALIGN_PARAGRAPH.CENTER
    para.paragraph_format.keep_with_next = True
    para.paragraph_format.space_before = Pt(6)
    para.add_run().add_picture(str(ROOT / file), width=Cm(width_cm))
    cap = p(caption, after=10, align=WD_ALIGN_PARAGRAPH.CENTER)
    for r in cap.runs:
        font(r, size=9, color='5B6B7A')


def footer_page_number():
    para = doc.sections[0].footer.paragraphs[0]
    para.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = font(para.add_run(), size=9, color='8A96A3')
    for tag, text in (('begin', None), (None, 'PAGE'), ('end', None)):
        if tag:
            el = OxmlElement('w:fldChar')
            el.set(qn('w:fldCharType'), tag)
        else:
            el = OxmlElement('w:instrText')
            el.set(qn('xml:space'), 'preserve')
            el.text = text
        run._r.append(el)


sec = doc.sections[0]
sec.page_width, sec.page_height = Cm(21.0), Cm(29.7)
sec.left_margin = sec.right_margin = sec.top_margin = sec.bottom_margin = Cm(2.5)
normal = doc.styles['Normal']
normal.font.name = FONT
normal.element.get_or_add_rPr().get_or_add_rFonts().set(qn('w:eastAsia'), FONT)
normal.font.size = Pt(10.5)
footer_page_number()
doc.core_properties.title = '편의점 진열대 자동 보충 협동로봇 기획안 v3'
doc.core_properties.author = '협동로봇실습 팀'

title = doc.add_paragraph()
font(title.add_run('편의점 진열대 자동 보충 협동로봇 기획안'), size=18, bold=True, color='222222')
p('v3 · ROS 2 전환, 손목 카메라 장착·보정, 키오스크·관리 화면 설계와 구현 (기획안_02 기반)')
p('고객이 키오스크에서 상품을 결제하면 재고 관리 시스템에 바로 반영되고, 협동로봇이 재고 박스에서 같은 상품을 꺼내 빈 칸을 채운다. '
  '로봇은 손목 카메라로 진열대를 순찰해 잘못 놓인 상품도 원래 칸으로 옮긴다. 고객이 매대 앞에 있으면 로봇은 멈춰 기다리고, '
  '고객이 떠난 뒤 이어서 작업한다.')
figure('images/demo_customer_view.png', '그림 1. 고객 시점 콘셉트 이미지 (생성형 AI로 제작)', 8.8)

h1('1. 기획 배경과 목표')
p('편의점 진열대는 판매로 빈 칸이 생기고, 고객이 상품을 다른 칸에 두는 일이 반복된다. 본 프로젝트는 판매 기록과 진열 상태를 연결해, '
  '사람이 매대를 확인하지 않아도 보충과 정리가 이루어지는 과정을 소형 실험 환경에서 구현한다.')
bullet(('판매 연동 보충: ', '결제 → 재고 DB 반영 → 빈 칸을 재고 박스에서 채움'))
bullet(('순찰 기반 정리: ', '손목 카메라로 칸을 확인해 오배치 상품을 원래 칸으로 옮김'))
bullet(('사람 감지 안전 연동: ', '고객이 있으면 로봇이 그 자리에서 일시정지, 떠나면 이어서 작업'))
bullet(('표준 진열 케이스: ', '상품 모양과 관계없이 같은 손잡이를 같은 동작으로 잡음'))

h1('2. 기획안_02 대비 변경 사항')
table(['항목', '기획안_02', '기획안_03 (이번)'], [
    ['로봇 제어', 'DART Studio에서 main.drl 실행|사장용 PC와 TCP 20000 소켓', '두산 ROS 2 드라이버(doosan-robot2) 서비스를|사장용 PC에서 직접 호출 (robot_link 노드)'],
    ['안전 경로', 'Modbus 레지스터 → DRL 감시 스레드|(DRL은 이동 중 메시지를 못 읽음)', 'safety 노드가 드라이버 일시정지·재개 직접 호출|이동 중 0.5초 안에 정지 (에뮬레이터 확인)'],
    ['마커 ID', '상품 0~3, 칸 100~103', '케이스 0~15 (케이스마다 다름, 중복 결제 방지), 칸 20~23 (DICT_4X4_50은 ID 0~49만 있음)'],
    ['손목 카메라', '종류·장착 미정', 'Intel RealSense D435, 그리퍼(SCHUNK EGP)에|3D 프린트 클램프로 장착'],
    ['카메라 위치', '미정', 'ChArUco 보드 손-눈 보정 (handeye 노드)'],
    ['위치 보정', 'OFFSET dx·dy·dz 메시지', '티칭 때 본 마커 위치와 비교하는 상대 보정|±30 mm, 회전 10° 넘으면 중단'],
    ['티칭', '펜던트 좌표를 손으로 기록', 'teach 도구: 현재 자세를 poses.yaml에 바로 저장'],
    ['PC 프로그램', 'kiosk.py, owner_ui.py 각 한 프로세스', '사장용 PC: ROS 2 노드 6개 + 카메라·로봇 드라이버|고객용 PC: ROS 없는 PyQt 키오스크'],
], [2, 4, 5])

h1('3. 시스템 구성')
h2('3.1 장비')
table(['장비', '역할', '비고'], [
    ['고객용 PC', '키오스크 결제, 사람 감지', 'Wi-Fi, 웹캠 1대 (스캔 영역 + 매대 앞)'],
    ['사장용 PC', 'ROS 2 노드: 재고 DB, 작업 계획, 비전, 로봇 제어, 관리 화면', 'Ubuntu 22.04 + ROS 2 Humble|유선(로봇망 192.168.137.x) + Wi-Fi'],
    ['두산 M0609', '보충, 순찰, 원위치 정리', '192.168.137.100, 충돌 감지·비상정지'],
    ['그리퍼', 'SCHUNK EGP (전동 평행 그리퍼)', '툴 디지털 출력 1/2로 여닫음, 크기(40/64) 실측 예정'],
    ['손목 카메라', 'Intel RealSense D435', '그리퍼 몸체에 클램프 장착, USB 3으로 사장용 PC'],
    ['진열대', '2×2 양면 개방, 칸당 케이스 1개', '앞 = 고객, 뒤 = 로봇, 칸 바닥에 칸 마커'],
    ['재고 박스·Drop zone', '케이스 눕혀 보관 / 맞바뀐 상품 임시 자리', '마커가 위를 향함'],
], [2, 4, 4])
h2('3.2 소프트웨어 구성')
table(['위치', '노드·프로그램', '역할'], [
    ['고객용 PC|kiosk.py (PyQt6)', 'Kiosk UI', '장바구니(−/+), 결제, 결과 화면. 실패 후 다시 시도해도 같은 주문번호'],
    ['', 'Checkout Scanner', '스캔 영역 안 케이스 마커 0~15가 0.5초 보이면 담음, 종류 = ID÷4. 한 주문에서 같은 케이스는 한 번만'],
    ['', 'Presence Detector', 'MediaPipe Pose 사람 감지, 1.5초 유지, 1초마다 PERSON 전송'],
    ['사장용 PC|ROS 2', 'store_server', '키오스크 TCP 21000, store.db, 매장 상태 1 Hz 발행'],
    ['', 'task_planner', '보충 대기열, 순찰 판정·정리 계획, 비전 보정, 사람 있으면 새 작업 보류'],
    ['', 'robot_link', '액션 /robot/task (HOME·LOOK·PICK·PLACE), 실행 중 새 명령 거절'],
    ['', 'wrist_vision', 'ArUco 인식·3D 자세, 사용 ID만 통과, /vision/look'],
    ['', 'safety', '사람 감지 또는 키오스크 신호 3초 끊김 → 일시정지, 3초 비면 재개'],
    ['', 'owner_ui (PyQt6)', '진열대 2×2 상태, 재고·매출, 손목 카메라, 작업 로그, 순찰·자동 보충·입고'],
    ['', 'realsense2_camera, dsr_bringup2', 'RealSense 드라이버, 두산 ROS 2 드라이버 (공식 패키지)'],
    ['', 'teach, handeye', '티칭 도구, 손-눈 보정 도구 (설치·보정 때만 실행)'],
    ['로봇 제어기', 'DRCF', '동작 실행, 충돌 감지, 비상정지 (실제 안전 담당)'],
], [2, 3, 6])
p('고객용 PC는 로봇과 직접 통신하지 않는다. 로봇 명령은 로봇망에 유선으로 연결된 사장용 PC만 보낸다. '
  '구조도에서 점선 틀은 장치 또는 실행 단위, 굵은 실선은 프로세스·장치 사이 통신, 점선은 한 프로세스 안의 호출이다. '
  '빨간 선은 작업 계획(task_planner)을 거치지 않는 안전 신호 경로다.')
figure('architecture_v3.png', '그림 2. 시스템 구조도 v3 (원본: architecture_v3.drawio, gen_architecture_v3.py)', 16.0)
h2('3.3 현장 배치')
p('로봇은 테이블 한쪽 끝 가운데에 고정되어 있어, 로봇 앞쪽 테이블 면을 재고 박스 자리로 쓰고 반대쪽 끝에 진열대를 붙인다. '
  '고객은 진열대 앞, 로봇은 진열대 뒤에서 작업하므로 두 공간이 진열대를 경계로 나뉜다.')
figure('layout_top_view.png', '그림 3. 위에서 본 현장 배치 (축척 아님)', 6.4)

h1('4. 운영 시나리오')
figure('images/demo_robot_view.png', '그림 4. 로봇 시점 콘셉트 이미지 (생성형 AI로 제작, 관리 PC 화면 내용은 예시)', 7.6)
h2('4.1 판매와 보충')
step('고객이 매대에서 케이스를 꺼내 키오스크 웹캠의 스캔 영역에 뒷면 마커를 보여 준다.')
step('키오스크가 상품을 장바구니에 담고, 결제하면 SALE 메시지를 사장용 PC로 보낸다.')
step('store_server가 진열 수량을 1 줄이고, task_planner가 해당 상품을 보충 대기열에 넣는다.')
step('자동 보충이 켜져 있고 사람이 3초 동안 감지되지 않으면 보충을 시작한다.')
step('로봇이 칸을 먼저 보고 실제로 비어 있는지 확인한 뒤, 박스 위에서 마커로 같은 상품 케이스를 찾는다.')
step('마커 위치로 보정값을 계산해 손잡이를 잡고, 90° 세워 빈 칸에 뒤쪽에서 넣는다. 결과를 robot_log에 기록한다.')
h2('4.2 순찰과 원위치 정리')
p('로봇이 칸 S1~S4 앞으로 차례로 이동해(LOOK) 손목 카메라로 상태를 확인한다. 칸당 케이스가 1개라 한 번에 판단할 수 있다. '
  '판정 결과는 관리 화면의 진열대 카드에 색으로 표시된다.')
table(['순찰 결과', '처리'], [
    ['칸 바닥 마커가 보임', '빈 칸 → 원래 상품으로 보충'],
    ['케이스 마커 ID = 칸 번호', '정상'],
    ['케이스 마커 ID ≠ 칸 번호, 원래 칸이 빔', '원래 칸으로 이동'],
    ['원래 칸이 이미 차 있음', '재고 박스로 반납, 여분 재고 +1'],
    ['두 상품이 서로 칸이 바뀜', 'Drop zone에 잠시 둠 → 다른 하나 이동 → 다시 가져옴'],
    ['마커가 하나도 안 보임', '0.5초 간격으로 3번 다시 촬영, 그래도 없으면 인식 불가로 표시'],
], [4, 5])
h2('4.3 안전 연동')
bullet('고객용 PC 웹캠이 키오스크와 매대 앞을 함께 본다.')
bullet('사람이 감지되면 safety 노드가 작업 계획을 거치지 않고 두산 드라이버에 바로 일시정지(move_pause)를 보낸다. '
       '로봇은 이동 중이라도 그 자리에서 멈추고, 사람이 3초 동안 보이지 않으면 하던 동작을 이어서 한다(move_resume).')
bullet('같은 신호로 task_planner는 새 작업을 시작하지 않고, 단계 사이에서는 대기 자세로 가서 기다린다.')
bullet('키오스크 신호가 3초 동안 오지 않으면(연결 끊김) 사람이 있는 것으로 보고 멈춘다.')
bullet('robot_link는 한 번에 한 동작만 받아, 다른 명령이 섞여 들어가지 않게 한다.')
bullet('이 기능은 편의 기능이며, 실제 안전은 로봇의 충돌 감지와 비상정지 장치가 담당한다.')

h1('5. 진열 케이스와 현장 구성')
h2('5.1 진열 케이스')
p('상품 모양과 관계없이 로봇이 같은 동작으로 잡도록, 모든 상품을 같은 케이스에 고정한다. 고객은 케이스째 가져가 결제한다.')
figure('case_model_preview.png', '그림 5. 진열 케이스 러프 3D 모델 (case_model.stl). 과자, 벨크로 끈, 마커는 그림 표시용', 7.9)
table(['부위', '설계', '임시 치수 (mm)'], [
    ['바닥판 + 뒤판', '과자를 뒤판에 세워 둠', '폭 130, 깊이 100, 높이 200, 두께 4'],
    ['삼각 옆판 (좌우)', '넘어짐 방지, 벨크로 끈 관통 구멍', '높이 185, 바닥 길이 80'],
    ['벨크로 구멍', '뒤판에 붙여 위아래 2쌍, 끈이 과자를 감싸고 뒤판 뒤에서 맞물림', '높이 50~75, 125~150 / 폭 6'],
    ['정사각 손잡이', '뒤판에서 로봇 쪽으로 돌출, 끝면에 ArUco 마커', '끝면 34×34, 돌출 30, 높이 83~117, 마커 30×30'],
], [2, 5, 3])
p('손잡이 높이는 벨크로 구멍과 겹치지 않게 정해, 그리퍼가 끈에 걸리지 않는다. 손잡이 폭은 처음 40 mm였으나 그리퍼 최대 열림에 비해 빠듯해 잡다가 가끔 부딪혀서 34 mm로 줄였다.')
h2('5.2 진열대와 재고 박스')
bullet('진열대는 2×2 칸, 앞뒤 모두 개방. 칸 바닥 가운데의 칸 마커는 케이스가 있으면 가려지고, 비면 보인다.')
bullet('재고 박스 4개에는 케이스를 뒷판이 위로 오게 눕혀 보관한다. 손목 카메라가 위에서 마커 ID로 필요한 상품을 고른다.')
bullet('손잡이를 위에서 잡고 들어 올리며 90° 돌리면 케이스가 서고 손잡이가 수평이 되어, 매대에 뒤쪽에서 넣을 수 있다.')
h2('5.3 마커 규격')
table(['대상', 'ID', '부착 위치'], [
    ['상품 케이스 (4종 × 4개)', '0~15, 종류 = ID÷4 (0~3 → S1, 4~7 → S2 …)', '손잡이 끝면'],
    ['칸 S1~S4', '20~23', '칸 바닥 가운데'],
    ['손-눈 보정 보드', 'ChArUco 5×7, DICT_5X5_100', '테이블 (보정할 때만)'],
], [3, 3, 3])
p('매장 마커는 ArUco DICT_4X4_50을 쓴다(ID 0~49). 손잡이 끝면 34×34 mm에 검은 부분 30×30 mm, 둘레 2 mm는 흰 여백이다(인쇄물은 40 mm로 나오므로 여백을 2 mm만 남기고 잘라 붙인다. 손잡이는 흰색으로 출력해 여백을 보탠다). '
  '인쇄용 PDF(markers_A4.pdf: 케이스 16장 + 칸 4장, charuco_A4.pdf)는 렌더링해 인식과 크기(30.0 mm)를 확인했다. '
  '보정 보드는 매장 마커와 섞이지 않게 다른 사전을 쓴다.')

h1('6. 손목 카메라')
h2('6.1 장착')
p('RealSense 브래킷을 그리퍼 몸체에 고정하는 클램프를 3D 프린트로 만든다. 팔 쪽 손목은 6축과 함께 돌지 않아 그리퍼를 90° 돌릴 때 카메라가 '
  '따라오지 않으므로, 6축과 함께 도는 그리퍼의 사각 몸체에 단다. 앞·뒤 두 쪽이 몸체를 감싸고 양옆 귀에서 M3×16으로 조이며, '
  '브래킷은 M3×10과 너트로 앞판에 붙인다. 카메라는 손가락 방향을 본다.')
figure('camera_mount/B_egp40_preview.png', '그림 6. EGP 40용 카메라 클램프 조립 미리보기 (camera_mount.py로 생성, EGP 64용도 있음)', 15.0)
h2('6.2 손-눈 보정')
bullet('테이블에 고정한 ChArUco 보드를 여러 자세에서 보고, 플랜지 자세(TF)와 보드 자세(solvePnP)를 짝지어 cv2.calibrateHandEye로 '
       '플랜지 → 카메라 관계를 구한다. 결과는 camera.yaml로 저장되고 정적 TF로 발행된다.')
bullet('자동 모드는 보드 중심을 계속 바라보도록 카메라를 15°·25° 기울이고 비튼 19개 자세를 돈다.')
bullet('에뮬레이터 검증: 설계 추정값에서 5.4 mm·2.0° 어긋나게 단 가상 카메라를 보정해 0.5 mm·0.09° 이내로 찾았다(잔차 0.5 mm, 0.23°).')
h2('6.3 위치 보정')
p('각 위치를 티칭할 때 같은 보기 자세에서 본 마커 위치(base 좌표)를 기준으로 저장해 두고, 실행할 때 다시 본 위치와의 차이만큼 '
  '잡기·놓기 자세를 옮긴다. 5프레임 중앙값을 쓰며, 차이가 ±30 mm 또는 회전 10°를 넘으면 접근을 중단한다. '
  '손-눈 보정의 위치 오차는 기준과 실행에 똑같이 들어가 상쇄된다. 에뮬레이터에서 상자를 (12, −8, 0) mm 옮겼을 때 '
  '(12.0, −7.9, 0.8) mm로 계산되었고, 로봇이 그만큼 옮긴 자세로 정확히 이동했다.')

h1('7. 통신과 데이터')
h2('7.1 고객용 PC ↔ 사장용 PC (TCP 21000)')
table(['메시지', '응답·용도'], [
    ['SALE,주문ID,상품ID,수량', 'OK / DUP(같은 주문 재전송) / OUT_OF_STOCK. 키오스크는 상품마다 주문ID-상품 번호를 씀'],
    ['PERSON,0 또는 1 (1초마다)', '사람 감지. 3초 동안 없으면 사람 있음으로 처리'],
], [4, 6])
h2('7.2 사장용 PC 안 (ROS 2)')
table(['종류', '이름', '보내는 쪽 → 받는 쪽, 내용'], [
    ['토픽', '/store/sale, /store/state', 'store_server → task_planner / owner_ui: 결제, 칸 상태·재고·매출 (1 Hz)'],
    ['토픽', '/store/person_present, /safety/hold', 'store_server → safety → task_planner·owner_ui: 사람 감지, 작업 보류'],
    ['액션', '/robot/task', 'task_planner → robot_link: HOME·LOOK·PICK·PLACE, 위치 이름, 보정값'],
    ['서비스', '/vision/look, /store/record', 'task_planner → wrist_vision / store_server: 마커 조회, 재고 변화 기록'],
    ['서비스', '/planner/patrol, /planner/auto, /planner/teach_ref', 'owner_ui·teach → task_planner: 순찰, 자동 보충, 보정 기준 기록'],
    ['드라이버', '/dsr01/motion/*, /dsr01/io/*', 'robot_link·safety → 두산 드라이버: 이동, 완료 확인, 그리퍼, 일시정지·재개'],
], [1.5, 3.5, 6])
h2('7.3 재고 데이터')
table(['사건', '진열 수량', '여분 수량'], [
    ['결제', '−1', ''],
    ['보충 (박스 → 칸)', '+1', '−1'],
    ['원위치 이동', '변화 없음', ''],
    ['박스로 반납', '−1', '+1'],
    ['입고 (관리 화면 버튼)', '', '+1'],
], [5, 2, 2])
p('store.db는 products(ID, 이름, 가격, 지정 칸), inventory(진열 수량, 여분 수량), sales(주문ID, 시각, 상품, 수량, 금액), '
  'robot_log(사건, 출발, 목적, 상품, 결과, 상세) 테이블로 구성한다. 성공한 작업만 재고를 바꾸고, 실패·건너뜀도 robot_log에 남긴다. '
  '칸 상태 코드는 0 빈칸, 1 정상, 2 오배치, 3 인식 불가다.')

h1('8. 예외 처리')
table(['상황', '처리'], [
    ['박스에서 필요한 상품 마커를 못 찾음', '재고 없음(NO_STOCK)으로 기록하고 작업 중단, 관리 화면 로그에 표시'],
    ['넣으려는 칸이 이미 차 있음', '삽입 중단(SKIP), 칸 상태를 기록'],
    ['위치 보정값이 ±30 mm 또는 10°를 넘음', '접근 중단, 원인을 로그에 남김'],
    ['결제 메시지 재전송·결제 실패 후 다시 시도', '같은 주문ID는 한 번만 반영(DUP)'],
    ['고객용 PC 연결 끊김', '3초 뒤 사람 있음으로 처리해 로봇 일시정지, 키오스크는 자동 재접속'],
    ['로봇 동작 실패 (도달 불가 등)', '그 자리에서 정지, 임의 복귀 이동 없음, 원인 표시 후 대기 자세'],
    ['실행 중에 다른 동작 명령', 'robot_link가 거절'],
    ['순찰 중 인식 불가', '0.5초 간격 3번 다시 촬영, 그래도 안 되면 인식 불가로 표시'],
], [4, 6])

h1('9. 화면 설계 (UI 시안)')
p('두 화면 모두 PyQt6로 만들고 같은 스타일(밝은 회색 바탕, 흰 카드, 파랑 강조색, 상태는 색 칩)을 쓴다. '
  '아래 그림은 실제 프로그램을 합성 영상·에뮬레이터로 실행해 캡처한 것이다.')
h2('9.1 키오스크 (고객용 PC)')
p('고객이 직접 쓰는 화면이라 글자와 버튼을 크게 하고, 터치로도 누를 수 있게 했다. 실제 키오스크에서는 전체 화면(--fullscreen)으로 띄운다.')
figure('images/kiosk_1_scan.png', '그림 7. 키오스크 기본 화면 (상품 2개를 스캔해 담은 상태)', 13.0)
table(['영역', '내용'], [
    ['위쪽 상태 칩', '고객 감지(주황: 고객 감지됨 · 로봇 대기 / 회색: 고객 없음), 서버 연결(초록 / 빨강)'],
    ['카메라 화면 (왼쪽)', '웹캠 영상(거울처럼 좌우 반전), 스캔 사각형. 마커가 들어오면 사각형·마커 테두리가 초록으로 바뀜'],
    ['안내 문구', '"상품 케이스 뒷면의 마커를 사각형 안에 보여 주세요" → 담으면 "✔ 상품2 담았습니다"'],
    ['장바구니 (오른쪽)', '상품별 줄: 이름, − 수량 +, 금액. 비어 있으면 "담긴 상품이 없습니다"'],
    ['합계·버튼', '큰 파란 합계, 비우기 / 결제하기 (장바구니가 비면 결제하기 비활성)'],
], [3, 7])
figure('images/kiosk_results.png', '그림 8. 결제 결과 화면: 완료(왼쪽, 3초 뒤 처음 화면) / 실패(오른쪽, 재고 없음 · 다시 시도 · 돌아가기)', 16.0)
p('결제가 실패하면 이유(재고 없음, 서버 연결 끊김)를 보여 주고, 다시 시도할 때 같은 주문번호를 써서 서버가 두 번 반영하지 않는다.')
h2('9.2 관리 화면 (사장용 PC)')
p('사장이 매장과 로봇 상태를 한눈에 보는 화면이다. 진열대는 고객 쪽에서 본 배치 그대로 2×2로 그리고, 칸 상태를 색으로 구분한다.')
figure('images/owner_ui.png', '그림 9. 관리 화면 (에뮬레이터 + 가상 진열대: S1 빈칸, S2 정상, S3 오배치, S4 인식 불가)', 16.0)
table(['영역', '내용'], [
    ['위쪽 상태 칩', '로봇(작업 중 파랑 / 대기 회색 / 오류 빨강), 안전(작업 가능 초록 / 고객 감지·신호 없음으로 정지 주황)'],
    ['진열대 2×2', '마지막 순찰 결과. 정상 초록, 빈칸 회색, 오배치 주황, 인식 불가 빨강. 칸의 상품과 DB 진열 수량'],
    ['재고·매출', '상품별 가격·진열·여분(0이면 빨강), 입고 +1 버튼, 누적 판매 건수·매출'],
    ['손목 카메라', '인식된 마커 테두리·ID·좌표축이 그려진 RealSense 영상'],
    ['작업 로그', '시간순(최신이 위). 순찰 결과·정리 작업·보정값·실패 원인을 문장으로 표시'],
    ['버튼', '순찰 시작, 자동 보충 켜기/끄기 (켜면 결제된 상품을 사람이 없을 때 자동 보충)'],
], [3, 7])

h1('10. 구현 현황 (실제 로봇 시험 전)')
p('사장용 PC 노드와 키오스크를 구현하고, 두산 에뮬레이터(가상 모드)와 가상 손목 카메라(가상 진열대를 TF대로 투영)로 전체 흐름을 확인했다.')
table(['항목', '결과'], [
    ['단위 시험', '순찰 판정·정리 계획·재고 DB·보정 계산·손-눈 보정·자세 변환 7개, 키오스크 판정 2개 통과'],
    ['결제 → 순찰 → 정리', '결제 2건 → S1 빈칸·S3 오배치 판정 → 반납·보충 실행, DB와 관리 화면 반영'],
    ['이동 중 사람 감지', '감지 0.5초 안에 정지, 사람이 떠나고 3초 뒤 이어서 이동해 목표 도착'],
    ['비전 보정', '(12, −8, 0) mm 이동 → (12.0, −7.9, 0.8) mm, 로봇 좌표 계산값과 일치'],
    ['손-눈 보정', '5.4 mm·2° 어긋난 카메라를 0.5 mm·0.09° 이내로 복원'],
    ['키오스크', '합성 영상으로 스캔·중복 방지·결제 OK·재고 없음 화면 확인'],
    ['실제 장비', '웹캠 마커 인식(ID 6종 15초 연속), 키오스크 화면 실행 확인. 로봇·RealSense 시험은 실습실에서'],
], [3, 7])

h1('11. 검증 계획 (실제 로봇)')
table(['시나리오', '확인 내용'], [
    ['결제 1건', 'DB 진열 수량 −1, 사람이 떠난 뒤 같은 상품으로 보충'],
    ['고객이 매대 앞에 서 있음', '보충이 시작되지 않고, 떠난 뒤 시작'],
    ['보충 중 사람 등장', '그 자리에서 일시정지, 떠나고 3초 뒤 재개'],
    ['케이스를 1~2 cm 밀어 둠', '보정값이 민 만큼 나오고 정상적으로 잡음'],
    ['오배치 1건, 맞바뀜 1건', '순찰로 찾아 원래 칸 복귀, Drop zone 임시 사용'],
    ['결제 없이 가져감', '순찰에서 빈 칸 발견, 보충'],
    ['재고 소진', '보충 대신 재고 없음 기록'],
], [4, 6])
p('박스 집기 성공률, 칸 삽입 성공률, 순찰 판정 정확도, 결제부터 보충 완료까지 걸린 시간을 속도 30%부터 올려 가며 반복 측정하고, '
  '시험 횟수와 성공·실패 건수를 함께 보고한다.')

h1('12. 남은 결정·확인 사항')
table(['항목', '필요한 정보 또는 시험'], [
    ['그리퍼 손가락 최대 열림', '실측해 손잡이 34 mm에 한쪽 3 mm 이상 여유가 있는지 확인'],
    ['컨트롤러 버전', '2.x/3.x에 맞는 드라이버 빌드 (3.x용 빌드 준비됨)'],
    ['로봇 작업 반경과 배치', '진열대 뒤쪽 4칸과 재고 박스 4곳에 모두 닿는지 실측'],
    ['티칭 19개(대기 1, 보기 9, 잡기 9), 보정 기준 13개', 'teach 도구로 실습실에서 기록. 접근점은 잡기 자세에서 80 mm 물러난 자세로 자동 계산'],
    ['손-눈 보정', '실제 보드로 잔차 5 mm·1° 이하 확인'],
    ['ROS 연결 중 직접 교시', '팔 버튼으로 손으로 옮길 수 있는지 (안 되면 teach 도구로 조금씩 이동)'],
    ['상품 4종과 가격', 'DB 초기값 (store.yaml)'],
], [4, 6])

h1('13. 산출물')
bullet('ROS 2 패키지: store_robot (노드 6개 + teach·handeye 도구 + 키오스크), store_robot_interfaces')
bullet('설정: poses.yaml(티칭), camera.yaml(손-눈 보정), store.yaml(상품), store_marker_refs.yaml(보정 기준)')
bullet('하드웨어: 진열 케이스 case_model.py/stl, 카메라 클램프 camera_mount.py/stl')
bullet('인쇄물: markers_A4.pdf, charuco_A4.pdf')
bullet('문서: 시스템 구조도 architecture_v3.drawio/png, 실습실 체크리스트, 시험 기록, 시연 영상, 발표 자료')
bullet('저장소: github.com/Maeng-MinYeong/kw-cobot-practice (비공개)')

doc.save(OUT)
print('written', OUT, OUT.stat().st_size)

if '--pdf' in sys.argv and 'DOC_FONT' not in os.environ:
    with tempfile.TemporaryDirectory() as tmp:
        nanum = Path(tmp) / OUT.name
        subprocess.run([sys.executable, __file__], check=True, stdout=subprocess.DEVNULL,
                       env=dict(os.environ, DOC_FONT='NanumGothic', DOC_OUT=str(nanum)))
        subprocess.run(['soffice', f'-env:UserInstallation=file://{tmp}/lo', '--headless', '--convert-to', 'pdf',
                        '--outdir', tmp, str(nanum)], check=True, stdout=subprocess.DEVNULL)
        shutil.move(nanum.with_suffix('.pdf'), OUT.with_suffix('.pdf'))
    print('written', OUT.with_suffix('.pdf'))
