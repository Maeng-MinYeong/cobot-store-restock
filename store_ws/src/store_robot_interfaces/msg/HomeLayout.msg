# HOME에서 같은 ROI로 관측한 세 컬러 프레임. header는 마지막 촬영 시각.
std_msgs/Header header
builtin_interfaces/Time first_stamp
int16 EMPTY=-1
int16 UNKNOWN=-2
# BOX1~4 순서. 단일 상품 마커의 실제 ID 또는 EMPTY/UNKNOWN.
int16[4] marker_ids
