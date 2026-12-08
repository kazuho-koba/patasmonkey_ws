builtin_interfaces/Time stamp

float32 left_cmd_rps
float32 right_cmd_rps

float32 left_pos_turns
float32 right_pos_turns

float32 left_vel_rps
float32 right_vel_rps

# ODriveボード全体のDC入力電流 [A]。正は消費、負は電源への回生。
# 左右モーターとブレーキ抵抗を含むODriveの推定値。他の電池負荷は含まない。
float32 ibus_a

float32 vbus_voltage

# 各軸のトルク生成電流の実測値 [A]。符号はODriveのq軸座標系。
# 左右の値は順次取得するため、位置stampと同時の測定値ではない。
float32 left_iq_measured_a
float32 right_iq_measured_a
