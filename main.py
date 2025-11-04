
from PCA9548Bus import MuxServos
import PA_WALK
import PA_ATTITUDE
import PA_IK

# 初始化舵机（通过PCA9548A的通道0连接PCA9685）
print("初始化舵机...")
servos = MuxServos()

def gesture(PIT,ROL,X):
    """
    设置目标姿态参数的函数
    
    参数:
        PIT: 俯仰角目标值
        ROL: 横滚角目标值  
        X: X轴方向目标值
        
    返回值:
        无返回值
        
    说明:
        该函数将传入的姿态参数保存为全局变量，作为目标姿态值
    """
    global PIT_goal,ROL_goal,X_goal
    PIT_goal = PIT
    ROL_goal = ROL
    X_goal = X

def mainLoop():
    """
    主控制循环函数，负责步态生成、姿态调节、高度控制和伺服输出等核心逻辑。

    全局变量说明：
        t: 当前步态周期时间
        R_H: 当前机器人高度
        PIT_S: 当前俯仰角度
        ROL_S: 当前滚转角度
        X_S: 当前X方向位置
        ges_x_1~ges_x_4: 前腿姿态补偿X方向分量
        ges_y_1~ges_y_4: 后腿姿态补偿Y方向分量

    参数说明：
        本函数不接受参数，但依赖多个全局变量进行运算。

    返回值说明：
        int: 若stop_run_node为1则返回0，表示主循环终止；否则无返回值。
    """
    global t
    global R_H
    global PIT_S,ROL_S,X_S
    global ges_x_1,ges_x_2,ges_x_3,ges_x_4
    global ges_y_1,ges_y_2,ges_y_3,ges_y_4

    # 行走步态周期更新逻辑
    if t >= (Ts * 2 + 0.5 - walk_speed):#一个完整的运动周期结束 walk
        t=0
    elif L == 0 and R == 0: # 点击摇杆时，L、R大于0
        t=0
    else:
        pass

    # 调用PA_WALK模块计算当前时刻的腿部轨迹
    P_=PA_WALK.cal_w(CG_X, CG_Y, l, abs(spd)*7, walk_h, walk_speed, t, L, L, R, R)

    # 高度调节器：根据目标高度H_goal调整当前高度R_H
    if R_H > H_goal:
        R_H = R_H - abs(R_H-H_goal) * Kp_H
    elif R_H<H_goal:
        R_H = R_H + abs(R_H-H_goal) * Kp_H
        
    # 姿态调节器：分别调节俯仰角、滚转角和X方向位置
    if PIT_S>PIT_goal:   #俯仰
        PIT_S=PIT_S-abs(PIT_S-PIT_goal)*Kp_G
    elif PIT_S<PIT_goal:
        PIT_S=PIT_S+abs(PIT_S-PIT_goal)*Kp_G

    if ROL_S>ROL_goal:   #滚转
        ROL_S=ROL_S-abs(ROL_S-ROL_goal)*Kp_G
    elif ROL_S<ROL_goal:
        ROL_S=ROL_S+abs(ROL_S-ROL_goal)*Kp_G
          
    if X_S>X_goal:   #X位置
        X_S=X_S-abs(X_S-X_goal)*Kp_G
    elif X_S<X_goal:
        X_S=X_S+abs(X_S-X_goal)*Kp_G
        
    # 姿态角度限位处理，防止超出允许范围
    if PIT_S>=pit_max_ang:PIT_S=pit_max_ang
    if PIT_S<=-pit_max_ang:PIT_S=-pit_max_ang
    if ROL_S>=rol_max_ang:ROL_S=rol_max_ang
    if ROL_S<=-rol_max_ang:ROL_S=-rol_max_ang


    # WALK模态下的重心调节
    P_G=PA_ATTITUDE.cal_ges(PIT_S,ROL_S,l,b,w,X_S,R_H)

    # 将计算得到的姿态补偿值分配给全局变量
    ges_x_1=P_G[0];ges_x_2=P_G[1]; ges_x_3=P_G[2]; ges_x_4=P_G[3];ges_y_1=P_G[4];ges_y_2=P_G[5]; ges_y_3=P_G[6]; ges_y_4=P_G[7]
    
    # 逆运动学计算：结合腿部轨迹和姿态补偿计算关节角度
    A_=PA_IK.ik(l1, l2, P_[0] + ges_x_1, P_[1] + ges_x_2, P_[2] + ges_x_3, P_[3] + ges_x_4,P_[4] + ges_y_1, P_[5] + ges_y_2, P_[6] + ges_y_3, P_[7] + ges_y_4)
    
    # 伺服输出：将计算得到的关节角度发送到伺服电机
    #腿1
    servos.position(4, init_1h + 90 - A_[0])  # 腿1大腿
    servos.position(5, (init_1s - 90) + cal_test_shank(A_[4]))  # 腿1小腿
    #腿2
    servos.position(6, init_2h - 90 + A_[1])  # 腿2大腿
    servos.position(7, (init_2s + 90) - cal_test_shank(A_[5]))  # 腿2小腿
    #腿3
    servos.position(8, init_3h - 90 + A_[2])  # 腿3大腿
    servos.position(9, (init_3s + 90) - cal_test_shank(A_[6]))  # 腿3小腿
    #腿4
    servos.position(10, init_4h + 90 - A_[3])  # 腿4大腿
    servos.position(11, (init_4s - 90) + cal_test_shank(A_[7]))  # 腿4小腿