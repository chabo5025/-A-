import heapq

# 1. 定义罗马尼亚地图的邻接表（存储城市间的实际公路距离）
romania_map = {
    'Arad': {'Zerind': 75, 'Sibiu': 140, 'Timisoara': 118},
    'Zerind': {'Arad': 75, 'Oradea': 71},
    'Oradea': {'Zerind': 71, 'Sibiu': 151},
    'Sibiu': {'Arad': 140, 'Oradea': 151, 'Fagaras': 99, 'Rimnicu Vilcea': 80},
    'Timisoara': {'Arad': 118, 'Lugoj': 111},
    'Lugoj': {'Timisoara': 111, 'Mehadia': 70},
    'Mehadia': {'Lugoj': 70, 'Drobeta': 75},
    'Drobeta': {'Mehadia': 75, 'Craiova': 120},
    'Craiova': {'Drobeta': 120, 'Rimnicu Vilcea': 146, 'Pitesti': 138},
    'Rimnicu Vilcea': {'Sibiu': 80, 'Craiova': 146, 'Pitesti': 97},
    'Fagaras': {'Sibiu': 99, 'Bucharest': 211},
    'Pitesti': {'Rimnicu Vilcea': 97, 'Craiova': 138, 'Bucharest': 101},
    'Bucharest': {'Fagaras': 211, 'Pitesti': 101, 'Giurgiu': 90, 'Urziceni': 85},
    'Giurgiu': {'Bucharest': 90},
    'Urziceni': {'Bucharest': 85, 'Vaslui': 142, 'Hirsova': 98},
    'Hirsova': {'Urziceni': 98, 'Eforie': 86},
    'Eforie': {'Hirsova': 86},
    'Vaslui': {'Urziceni': 142, 'Iasi': 92},
    'Iasi': {'Vaslui': 92, 'Neamt': 87},
    'Neamt': {'Iasi': 87}
}

# 2. 定义启发式函数h(n)：每个城市到终点Bucharest的直线距离（PPT右侧数据）
heuristic = {
    'Arad': 366,
    'Bucharest': 0,
    'Craiova': 160,
    'Drobeta': 242,
    'Eforie': 161,
    'Fagaras': 178,
    'Giurgiu': 77,
    'Hirsova': 151,
    'Iasi': 226,
    'Lugoj': 244,
    'Mehadia': 241,
    'Neamt': 234,
    'Oradea': 380,
    'Pitesti': 98,
    'Rimnicu Vilcea': 193,
    'Sibiu': 253,
    'Timisoara': 329,
    'Urziceni': 80,
    'Vaslui': 199,
    'Zerind': 374
}


def a_star_search(start, goal):
    """
    A*算法核心实现
    :param start: 起点城市
    :param goal: 终点城市
    :return: 最优路径列表, 总实际距离
    """
    # 优先队列：存储(综合代价f(n), 实际累计距离g(n), 当前节点, 路径)
    # 堆结构保证每次弹出f(n)最小的节点
    priority_queue = []
    heapq.heappush(priority_queue, (heuristic[start], 0, start, [start]))

    # 记录已访问节点的最小g(n)，避免重复处理
    visited = {}

    while priority_queue:
        f, g, current, path = heapq.heappop(priority_queue)

        # 终止条件：到达终点，直接返回结果
        if current == goal:
            return path, g

        # 若当前节点已被访问且g(n)更大，说明已有更优路径，跳过
        if current in visited and g >= visited[current]:
            continue
        visited[current] = g

        # 扩展当前节点的所有邻接城市
        for neighbor, distance in romania_map[current].items():
            new_g = g + distance  # 新的实际累计距离
            new_f = new_g + heuristic[neighbor]  # 新的综合代价f(n)=g(n)+h(n)
            new_path = path + [neighbor]  # 更新路径
            heapq.heappush(priority_queue, (new_f, new_g, neighbor, new_path))

    # 无可达路径
    return None, None


# 3. 执行算法：从Arad到Bucharest
start_city = 'Arad'
goal_city = 'Bucharest'
path, total_distance = a_star_search(start_city, goal_city)

# 4. 输出结果
print(f"A*算法 从{start_city}到{goal_city}的最优路径：")
print(" → ".join(path))
print(f"总实际距离：{total_distance} km")