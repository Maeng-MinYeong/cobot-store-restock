std_msgs/Header header
SlotState[] slots
string[] product_names  # 상품 ID 순서
int32[] prices          # 상품 ID 순서 (원)
int32[] displayed       # 상품 ID 순서의 진열 수량
int32[] box_stock       # 상품 ID 순서의 여분 수량
int32 sales_count       # 누적 판매 건수 (주문 줄 수)
int32 sales_amount      # 누적 매출 (원)
