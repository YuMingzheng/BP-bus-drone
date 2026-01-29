# 分支定价算法（Branch and Price）设计文档

## 1. 算法概述

分支定价算法（Branch and Price, B&P）是一种将**分支定界（Branch and Bound）**与**列生成（Column Generation）**相结合的精确求解方法。它特别适用于求解具有大量变量的整数规划问题。

### 1.1 问题背景

本问题是一个**无人机-公交车协同配送问题**：
- 无人机需要完成多个取货-送货订单
- 无人机可以飞行，也可以搭乘公交车进行远距离转移和充电
- 目标是最小化总飞行距离
- 约束包括：每个订单恰好被服务一次、无人机数量限制、电量续航限制、时间窗约束等

### 1.2 为什么需要分支定价

在列生成算法求解过程中，最终得到的线性规划（LP）松弛解可能不是整数解。例如，某些路径变量的取值可能是0.5，这意味着该路径"半选"——这在实际中是无意义的。

为了获得整数解，我们需要使用分支定界方法，在列生成的基础上进行分支，逐步消除分数解，最终得到整数最优解。

## 2. 算法框架

```
分支定价算法框架：
├── 初始化
│   ├── 使用CW算法生成初始列池
│   └── 创建根节点
├── 分支定界主循环
│   ├── 选择下界最小的待处理节点
│   ├── 求解该节点的列生成问题
│   │   ├── 构建限制主问题（RMP）
│   │   ├── 求解RMP得到LP松弛解
│   │   ├── 获取对偶值，更新子问题
│   │   ├── 求解子问题（SPPRC），生成新列
│   │   └── 重复直到没有负reduced cost的列
│   ├── 剪枝检查
│   │   └── 如果LB >= UB，剪枝
│   ├── 整数性检查
│   │   ├── 如果是整数解，更新全局最优
│   │   └── 如果是分数解，进行分支
│   └── 分支决策
│       ├── 选择分支变量（边/订单）
│       └── 创建两个子节点
└── 输出最优解
```

## 3. 分支策略设计

### 3.1 基于边的分支（Edge Branching）

这是本算法的主要分支策略，特别适合本问题的特点。

#### 原理

对于分数解，某些边的使用量可能是分数。例如：
- 边(i,j)在路径P1中被使用，P1的选择变量y1=0.6
- 边(i,j)在路径P2中被使用，P2的选择变量y2=0.4
- 边(i,j)的总使用量 = 0.6 + 0.4 = 1.0（整数）

或者：
- 边(i,j)的总使用量 = 0.7（分数）

对于使用量为分数的边，我们进行分支：
- **左分支**：禁止使用该边（使用量 = 0）
- **右分支**：强制使用该边（使用量 ≥ 1）

#### 选择标准

选择**最分数化**的边进行分支，即使用量最接近0.5的边：
```
fractionality = 0.5 - |usage - round(usage) - 0.5|
```

#### 实现方式

1. **禁止边约束**：将距离矩阵中该边的距离设为无穷大，使得子问题SPPRC不会生成使用该边的路径
2. **强制边约束**：在主问题中添加约束，要求使用该边的路径总选择量 ≥ 1

### 3.2 基于订单的分支（Order Branching）

作为备选分支策略。

#### 原理

当某个订单被多条路径"部分服务"时，进行分支：
- **左分支**：订单只能被路径集合A服务
- **右分支**：订单只能被路径集合B服务

### 3.3 分支策略选择

算法优先使用边分支策略，因为：
1. 边分支可以直接通过修改距离矩阵来影响子问题SPPRC
2. 边分支产生的子问题规模更均衡
3. 边分支在本问题中更容易产生快速收敛的效果

## 4. 核心数据结构

### 4.1 分支节点（BranchNode）

```java
class BranchNode {
    int id;                                    // 节点ID
    int parentId;                              // 父节点ID
    int depth;                                 // 节点深度
    double lowerBound;                         // LP松弛下界
    ArrayList<BranchConstraint> constraints;   // 分支约束列表
    ArrayList<Integer> availableColumnIndices; // 可用列的索引
}
```

### 4.2 分支约束（BranchConstraint）

```java
class BranchConstraint {
    BranchType type;  // 约束类型
    int param1;       // 参数1（边的起点/订单编号）
    int param2;       // 参数2（边的终点/路径索引）
}

enum BranchType {
    EDGE_MUST_USE,      // 必须使用某边
    EDGE_FORBIDDEN,     // 禁止使用某边
    ORDER_IN_ROUTE,     // 订单必须在某路径
    ORDER_NOT_IN_ROUTE  // 订单不能在某路径
}
```

### 4.3 列池（Column Pool）

```java
ArrayList<Route> columnPool;  // 存储所有生成的路径
```

在分支过程中，列池是**全局共享**的。每当在某个节点的列生成过程中产生新路径时，新路径会被添加到列池中，供其他节点使用。

## 5. 算法流程详解

### 5.1 初始化阶段

1. **构建扩展图**：从JSON算例文件中读取数据，构建时间拓展的网络图
2. **生成初始列**：使用CW（Clarke-Wright节约算法）生成初始可行路径
3. **创建根节点**：根节点没有任何分支约束，可以使用所有列

### 5.2 节点求解

对于每个分支节点：

1. **应用分支约束**：
   - 对于EDGE_FORBIDDEN约束，将对应边的距离设为无穷大
   - 对于其他约束，在主问题中添加相应的约束

2. **列生成迭代**：
   ```
   while (有负reduced cost的列) {
       求解RMP得到对偶值 π
       更新子问题的cost矩阵: cost[i][j] = distance[i][j] - π_i/2 - π_j/2
       求解SPPRC子问题，找到负reduced cost的路径
       将新路径添加到RMP和列池
   }
   ```

3. **恢复扩展图**：将修改过的距离矩阵恢复原状

### 5.3 分支决策

1. **计算边使用量**：统计每条边在所有被选中路径中的总使用量
2. **找最分数化的边**：选择使用量最接近0.5的边
3. **创建子节点**：
   - 左子节点添加EDGE_FORBIDDEN约束
   - 右子节点添加EDGE_MUST_USE约束

### 5.4 剪枝策略

1. **界剪枝**：如果节点的下界 ≥ 全局上界，则剪枝
2. **不可行剪枝**：如果节点的LP松弛问题不可行，则剪枝
3. **动态剪枝**：当找到更好的整数解时，从队列中移除所有下界 ≥ 新上界的节点

### 5.5 节点选择策略

使用**最佳优先搜索**（Best-First Search）：
- 优先处理下界最小的节点
- 下界相同时，优先处理深度较大的节点（有助于更快找到整数解）

## 6. 与列生成的协同

### 6.1 对偶值的处理

在每个节点的列生成中：
- 从限制主问题（RMP）获取对偶值 π
- 使用对偶值更新子问题SPPRC的cost矩阵
- 子问题产生的新列会同时添加到当前节点和列池

### 6.2 分支约束对子问题的影响

**EDGE_FORBIDDEN约束**：
- 直接修改距离矩阵，将禁止边的距离设为bigM
- 这样SPPRC子问题就不会生成使用该边的路径

**EDGE_MUST_USE约束**：
- 在主问题中添加约束：∑_{路径r使用边(i,j)} y_r ≥ 1
- 子问题不直接受影响，但主问题的对偶值会引导子问题生成使用该边的路径

## 7. 算法复杂度分析

### 7.1 时间复杂度

- **最坏情况**：指数级，因为分支树可能有2^n个节点
- **实际情况**：通过有效的剪枝策略，实际探索的节点数通常远小于理论最大值

### 7.2 空间复杂度

- **列池**：O(|列数|)，列数可能随分支过程增长
- **分支树**：O(|节点数| × |约束数|)

## 8. 使用示例

```java
// 读取算例
String path = "instances/60_3_6_2_2209.json";
ExtendGraph extendGraph = new ExtendGraph(path, -1, "lgb");

// 创建求解器
BranchAndBound bap = new BranchAndBound();
bap.setVerbose(true);  // 开启详细日志

// 求解
ArrayList<Route> routes = new ArrayList<>();
double obj = bap.solve(extendGraph, routes);

// 输出结果
System.out.println("最优目标值: " + obj);
System.out.println("探索节点数: " + bap.getExploredNodes());
for (Route r : routes) {
    if (r.getQ() > 0.001) {
        System.out.println("路径: " + r);
    }
}
```

## 9. 参数配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| EPS | 1e-6 | 数值计算容差 |
| INT_TOL | 1e-4 | 整数判断容差 |
| MAX_ITERATIONS | 10000 | 列生成最大迭代次数 |
| MAX_NODES | 5000 | 最大分支节点数 |

## 10. 输出解释

算法运行时会输出详细的日志信息：

```
[B&P] ========== 分支定价算法开始 ==========
[B&P] 订单数: 6
[B&P] 无人机数: 2
[B&P] 扩展图节点数: 150
[B&P] 初始列池大小: 12

[B&P] --- 处理节点 0 (深度=0, 约束数=0) ---
[B&P] 节点 0 LP松弛值: 45.6789
[B&P] 分支决策: EDGE_MUST_USE param1=5 param2=12 frac=0.4567
[B&P] 创建子节点: 1 和 2

[B&P] --- 处理节点 1 (深度=1, 约束数=1) ---
[B&P] 节点 1 LP松弛值: 46.1234
...

[B&P] *** 找到整数解! 目标值: 48.5678 ***
[B&P] *** 更新全局最优解! ***
...

[B&P] ========== 分支定价算法结束 ==========
[B&P] 探索节点数: 15
[B&P] 最终最优值: 47.8901
[B&P] 最优路径数: 3
```

## 11. 扩展建议

### 11.1 改进分支策略

1. **强分支（Strong Branching）**：在选择分支变量之前，对多个候选变量进行试分支，选择产生最大下界提升的变量
2. **可靠性分支（Reliability Branching）**：结合强分支和伪代价分支的优点

### 11.2 加速技术

1. **预处理**：在求解前进行问题简化
2. **启发式整数解**：在列生成后使用启发式方法快速找到整数解，提供更好的上界
3. **并行化**：多个分支节点可以并行求解

### 11.3 其他分支策略

1. **路径分支（Path Branching）**：对整条路径的选择进行分支
2. **顾客对分支（Customer-Pair Branching）**：对两个顾客是否在同一路径进行分支

## 12. 参考文献

1. Barnhart, C., Johnson, E. L., Nemhauser, G. L., Savelsbergh, M. W., & Vance, P. H. (1998). Branch-and-price: Column generation for solving huge integer programs. *Operations Research*, 46(3), 316-329.

2. Desrosiers, J., & Lübbecke, M. E. (2005). A primer in column generation. In *Column Generation* (pp. 1-32). Springer.

3. Feillet, D., Dejax, P., Gendreau, M., & Gueguen, C. (2004). An exact algorithm for the elementary shortest path problem with resource constraints: Application to some vehicle routing problems. *Networks*, 44(3), 216-229.
