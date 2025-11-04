class avg_filiter():
	"""
	平均值滤波器类
	
	该类实现了一个滑动平均值滤波器，用于对数据进行平滑处理。
	
	参数:
		cache_data: 列表，用于存储缓存数据的列表，其中：
			- cache_data[0] 存储缓存长度
			- cache_data[1] 存储当前 сумма 值
			- cache_data[2] 未使用
			- cache_data[3:] 存储实际数据
	
	注意：该实现会修改传入的cache_data列表
	"""
	def __init__(self,cache_data):
		self.cache = cache_data
		self.len = len(cache_data)
		self.cache[0] = self.len
		self.sum = 0
		# 计算初始数据的总和（从索引3开始的数据）
		for item in cache_data[3:]:
			self.sum += item
		self.cache[1] = self.sum
		
	def avg(self,new_data):
		"""
		添加新数据并计算平均值
		
		参数:
			new_data: 新的数据值，将被添加到数据队列中
			
		Returns:
			int: 当前数据队列的整数平均值（使用整除）
		"""
		# 更新总和：减去最旧的数据，加上新数据
		self.cache[1] = self.cache[1] - self.cache[3]
		self.cache[1] = self.cache[1] + new_data
		# 滑动窗口：移除最旧的数据，添加新数据
		self.cache[3:-1] = self.cache[4:]
		self.cache[-1] = new_data
		# 返回平均值（整除）
		return self.cache[1]//(self.len - 3)

