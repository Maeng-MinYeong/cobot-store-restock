# 칸 상태 코드
uint8 EMPTY=0
uint8 OK=1
uint8 MISPLACED=2
uint8 UNKNOWN=3
string slot          # S1~S4
uint8 status
int32 product_id     # 칸에 있는 상품, 없으면 -1
int32 displayed      # DB 진열 수량
