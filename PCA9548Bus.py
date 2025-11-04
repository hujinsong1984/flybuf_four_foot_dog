# ESP32-S3 + MPU6050 + PCA9685 + PCA9548A 控制程序（使用Servo模块）
from machine import I2C, Pin
import time
from servo import Servos

# ==================== 配置 ====================

# 主 I²C 总线（接 PCA9548A）
i2c_main = I2C(0, scl=Pin(5), sda=Pin(4), freq=100000)

# 传感器 I²C 总线（接 MPU6050）
i2c_sensor = I2C(1, scl=Pin(16), sda=Pin(17), freq=100000)

# PCA9548A 地址
PCA9548A_ADDR = 0x70

# PCA9685 地址（接在通道 0）
PCA9685_ADDR = 0x40

# MPU6050 地址
MPU6050_ADDR = 0x68

# 寄存器定义
MPU6050_WHO_AM_I = 0x75
MPU6050_PWR_MGMT_1 = 0x6B

# ==================== PCA9548A 通道控制 ====================

def select_channel(channel):
    """选择 PCA9548A 的通道 (0-7)"""
    if 0 <= channel <= 7:
        i2c_main.writeto(PCA9548A_ADDR, bytes([1 << channel]))
        time.sleep_ms(1)  # 确保通道切换完成
    else:
        raise ValueError("通道必须是 0-7")

def disable_all_channels():
    """关闭所有通道"""
    i2c_main.writeto(PCA9548A_ADDR, b'\x00')

# ==================== 带通道选择功能的舵机控制类 ====================

class MuxServos:
    def __init__(self, freq=50, min_us=600, max_us=2400, degrees=180):
        self.i2c = i2c_main
        self.mux_address = PCA9548A_ADDR
        self.channel = 0
        self.servo_address = PCA9685_ADDR
        
        # 选择对应的通道
        self.select_channel()
        
        # 初始化舵机控制器
        self.servos = Servos(self.i2c, self.servo_address, freq, min_us, max_us, degrees)
    
    def select_channel(self):
        """选择PCA9548A通道"""
        if 0 <= self.channel <= 7:
            self.i2c.writeto(self.mux_address, bytes([1 << self.channel]))
            time.sleep_ms(1)
        else:
            raise ValueError("通道必须是 0-7")
    
    def position(self, index, degrees=None, radians=None, us=None, duty=None):
        """设置舵机位置"""
        self.select_channel()
        return self.servos.position(index, degrees, radians, us, duty)
    
    def release(self, index):
        """释放舵机"""
        self.select_channel()
        self.servos.release(index)

# ==================== MPU6050 初始化 ====================

def init_mpu6050():
    """初始化 MPU6050"""
    print("初始化 MPU6050...")
    try:
        # 读取 WHO_AM_I
        who = i2c_sensor.readfrom_mem(MPU6050_ADDR, MPU6050_WHO_AM_I, 1)[0]
        if who != 0x68:
            raise OSError(f"MPU6050 身份错误: 0x{who:02X}")
        print(f"✅ MPU6050 身份验证通过 (0x{who:02X})")

        # 唤醒 MPU6050
        i2c_sensor.writeto_mem(MPU6050_ADDR, MPU6050_PWR_MGMT_1, b'\x00')
        print("✅ MPU6050 唤醒成功")
    except Exception as e:
        print("❌ MPU6050 初始化失败:", e)
        raise

# 定义陀螺仪类
class MPU6050:
    def __init__(self):
        self.i2c = i2c_main
        self.init_mpu6050()

    def init_mpu6050(self):
        """初始化 MPU6050"""
        print("初始化 MPU6050...")
        try:
            # 读取 WHO_AM_I
            who = self.i2c.readfrom_mem(MPU6050_ADDR, MPU6050_WHO_AM_I, 1)[0]
            if who != 0x68:
                raise OSError(f"MPU6050 身份错误: 0x{who:02X}")
            print(f"✅ MPU6050 身份验证通过 (0x{who:02X})")

            # 唤醒 MPU6050
            self.i2c.writeto_mem(MPU6050_ADDR, MPU6050_PWR_MGMT_1, b'\x00')
            print("✅ MPU6050 唤醒成功")
        except Exception as e:
            print("❌ MPU6050 初始化失败:", e)
            raise
    # 获取陀螺仪数据
    def get_gyro_data(self):
        """获取陀螺仪数据"""
        data = self.i2c.readfrom_mem(MPU6050_ADDR, 0x3B, 14)
        vals = {}
        vals["AcX"] = (data[0] << 8 | data[1]) / 16384.0
        vals["AcY"] = (data[2] << 8 | data[3]) / 16384.0
        vals["AcZ"] = (data[4] << 8 | data[5]) / 16384.0
        vals["Tmp"] = 36.53
        vals["GyX"] = (data[6] << 8 | data[7]) / 131.0
        vals["GyY"] = (data[8] << 8 | data[9]) / 131.0
        vals["GyZ"] = (data[10] << 8 | data[11]) / 131.0
        return vals
    
# ==================== 主程序 ====================

def mainTest():
    print("🚀 启动机器人控制系统...")
    
    # 扫描主总线
    devices = i2c_main.scan()
    print("主总线设备:", [hex(d) for d in devices])

    # 扫描传感器总线
    devices2 = i2c_sensor.scan()
    print("传感器总线设备:", [hex(d) for d in devices2])

    # 初始化MPU6050
    init_mpu6050()
    
    # 打印MPU6050陀螺仪数据
    print("开始打印 MPU6050 陀螺仪数据...")
    try:
        data = i2c_sensor.readfrom_mem(MPU6050_ADDR, 0x3B, 14)
        ax = (data[0] << 8 | data[1]) / 16384.0
        ay = (data[2] << 8 | data[3]) / 16384.0
        az = (data[4] << 8 | data[5]) / 16384.0
        gx = (data[6] << 8 | data[7]) / 131.0
        gy = (data[8] << 8 | data[9]) / 131.0
        gz = (data[10] << 8 | data[11]) / 131.0
        print("加速度: %.2f %.2f %.2f" % (ax, ay, az))
        print("角速度: %.2f %.2f %.2f" % (gx, gy, gz))
        time.sleep(0.1)
    except Exception as e:
        print("MPU6050获取数据错误:", e)
        time.sleep(1)

    # 初始化舵机（通过PCA9548A的通道0连接PCA9685）
    print("初始化舵机...")
    servos = MuxServos()
    
    # 测试舵机（通道4）
    print("测试舵机 P4...")
    for servoIdx in [4, 5, 6, 7, 8, 9, 10, 11]:
        for angle in [0, 90, 180, 90, 0]:
            print(f"设置舵机角度: {angle}°")
            servos.position(servoIdx, angle)
            time.sleep(1)
        time.sleep(1)
    
    print("✅ 系统运行正常！")

# ==================== 运行 ====================

# if __name__ == "__main__":
#     main()