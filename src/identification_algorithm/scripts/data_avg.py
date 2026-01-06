import os
import math

def clear_file(file_path):
    """
    暂时未使用
    清空指定文件的内容（独立函数，便于复用和异常处理）
    :param file_path: 要清空的文件路径
    """
    try:
        # 以"写模式"打开文件，会自动截断原有内容（清空文件）
        with open(file_path, 'w') as f:
            f.write('')  # 写入空字符串（也可直接省略这行，'w'模式已截断）
        print(f"已清空文件：{file_path}")
    except Exception as e:
        # 独立捕获清空文件的异常，不影响后续文件处理
        print(f"警告：清空文件 {file_path} 时失败：{str(e)}")

def calculate_column_stats(file_path, expected_cols):
    """
    计算单个文件中每列数据的平均值和方差
    :param file_path: 文件路径
    :param expected_cols: 预期的列数（用于校验数据格式）
    :return: 元组 (每列的平均值列表, 每列的方差列表)（若文件为空返回(None, None)）
    """
    columns = [[] for _ in range(expected_cols)]  # 按列存储数据
    
    try:
        with open(file_path, 'r') as f:
            for line_num, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue  # 跳过空行
                # 分割并转换为浮点数
                try:
                    elements = list(map(float, line.split()))
                except ValueError:
                    print(f"警告：文件 {file_path} 第 {line_num} 行包含非数字数据，已跳过该行")
                    continue
                # 校验列数是否符合预期
                if len(elements) != expected_cols:
                    print(f"警告：文件 {file_path} 第 {line_num} 行列数不符（预期 {expected_cols}，实际 {len(elements)}），已跳过该行")
                    continue
                # 按列添加数据
                for i in range(expected_cols):
                    columns[i].append(elements[i])
        
        # 处理空文件情况
        if all(len(col) == 0 for col in columns):
            print(f"警告：文件 {file_path} 无有效数据")
            return None, None
        
        # 计算每列平均值
        averages = [sum(col) / len(col) for col in columns]
        
        # 计算每列方差（样本方差，除以n-1）
        variances = []
        for col, avg in zip(columns, averages):
            n = len(col)
            if n <= 1:
                variances.append(0.0)  # 数据点不足时方差设为0
            else:
                # 计算平方差和
                squared_diff_sum = sum((x - avg) ** 2 for x in col)
                # 样本方差
                variance = squared_diff_sum / (n - 1)
                std_dev = math.sqrt(variance) if variance >= 0 else 0.0
                variances.append(std_dev)
        return averages, variances
    
    except Exception as e:
        print(f"处理文件 {file_path} 时出错：{str(e)}")
        return None, None



def process_files(base_dir, prefix, num_files, expected_cols, output_avg_file, output_var_file):
    """
    处理一类文件（如ft_data或rotation_data），计算每个文件的列平均值和方差，分别写入不同输出文件
    :param base_dir: 基础路径
    :param prefix: 文件前缀（如"ft_data_"）
    :param num_files: 文件数量
    :param expected_cols: 预期列数
    :param output_avg_file: 平均值输出文件名
    :param output_var_file: 方差输出文件名
    """
    all_averages = []  # 存储所有文件的平均值（每个元素是一个文件的列平均值列表）
    all_variances = []  # 存储所有文件的方差（每个元素是一个文件的列方差列表）
    
    # 遍历所有文件（0到num_files-1）
    for i in range(num_files):
        file_name = f"{prefix}{i}.txt"
        file_path = os.path.join(base_dir, file_name)
        
        # 计算当前文件的列平均值和方差
        avg, var = calculate_column_stats(file_path, expected_cols)
        if avg is not None and var is not None:
            all_averages.append(avg)
            all_variances.append(var)
    
    # 将平均值写入输出文件
    avg_output_path = os.path.join(base_dir, output_avg_file)
    with open(avg_output_path, 'w') as f:
        for avg_list in all_averages:
            # 格式化平均值为6位小数，用逗号分隔
            line = ','.join(f"{x:.6f}" for x in avg_list)
            f.write(f"{line}\n")
    
    # 将方差写入新的输出文件
    var_output_path = os.path.join(base_dir, output_var_file)
    with open(var_output_path, 'w') as f:
        for var_list in all_variances:
            # 格式化方差为6位小数，用逗号分隔
            line = ','.join(f"{x:.6f}" for x in var_list)
            f.write(f"{line}\n")
    
    print(f"已完成 {prefix} 类文件处理：")
    print(f"  - 平均值写入：{avg_output_path}")
    print(f"  - 方差写入：{var_output_path}")


if __name__ == "__main__":
    # 配置参数，数据文件夹的路径
    base_directory = "src/identification_algorithm/data/20260105_194838"
    num_files_per_type = 8  # 每类文件有8个
    
    # 处理ft_data类文件（每行6列）
    process_files(
        base_dir=base_directory,
        prefix="ft_data_",
        num_files=num_files_per_type,
        expected_cols=6,
        output_avg_file="ft_data_averages.txt",  # 平均值输出文件
        output_var_file="ft_data_std_dev.txt"   # 方差输出文件
    )
    
    # 处理rotation_data类文件（每行3列）
    process_files(
        base_dir=base_directory,
        prefix="rotation_data_",
        num_files=num_files_per_type,
        expected_cols=3,
        output_avg_file="rotation_data_averages.txt",  # 平均值输出文件
        output_var_file="rotation_data_std_dev.txt"   # 方差输出文件
    )
