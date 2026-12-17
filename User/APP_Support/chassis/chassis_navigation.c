/**
  * @file       chassis_navigation.c
  * @brief      自动哨兵静态地图定位导航
  * @note       根据地图模型.STL的内边界和宽台阶轮廓构建可见图路径。
  */
#include "chassis_navigation.h"
#include "chassis_behaviour.h"
#include "robot_param.h"
#include "stm32h7xx_hal.h"
#include <float.h>
#include <math.h>

#define CHASSIS_NAV_OBSTACLE_COUNT 2U
#define CHASSIS_NAV_GRAPH_NODE_COUNT (2U + CHASSIS_NAV_OBSTACLE_COUNT * 4U)
#define CHASSIS_NAV_DEG_TO_RAD 0.01745329251994329577f

typedef struct
{
    fp32 x_min_mm;
    fp32 x_max_mm;
    fp32 y_min_mm;
    fp32 y_max_mm;
} chassis_nav_rect_t;

typedef struct
{
    fp32 x_mm;
    fp32 y_mm;
    fp32 yaw_deg;
    uint32_t tick;
    uint8_t valid;
} chassis_nav_odom_t;

typedef struct
{
    fp32 x_mm;
    fp32 y_mm;
    fp32 yaw_deg;
    uint8_t active;
    uint32_t sequence;
} chassis_nav_target_t;

typedef struct
{
    fp32 x_mm;
    fp32 y_mm;
    fp32 yaw_deg;
    uint32_t sequence;
} chassis_nav_pose_t;

/*
 * STL外墙内边界为x=[0,12]m、y=[-8,0]m。
 * 两块宽台阶保留上侧和下侧各0.94m隧道，台阶按地面投影参与碰撞检测。
 */
static const chassis_nav_rect_t chassis_nav_obstacles[CHASSIS_NAV_OBSTACLE_COUNT] =
{
    {2500.0f, 4500.0f, -5000.0f, -940.0f},
    {7500.0f, 9500.0f, -7060.0f, -3000.0f},
};

/** @brief 将角度归一化到[-180, 180]度。 */
static fp32 chassis_nav_wrap_deg(fp32 angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

/** @brief 对数值执行对称限幅。 */
static fp32 chassis_nav_limit(fp32 value, fp32 max_abs)
{
    if (value > max_abs)
    {
        return max_abs;
    }
    if (value < -max_abs)
    {
        return -max_abs;
    }
    return value;
}

/** @brief 计算两个地图点的平面距离，单位mm。 */
static fp32 chassis_nav_distance(const chassis_nav_point_t *first, const chassis_nav_point_t *second)
{
    fp32 dx;
    fp32 dy;

    if (first == NULL || second == NULL)
    {
        return 0.0f;
    }
    dx = second->x_mm - first->x_mm;
    dy = second->y_mm - first->y_mm;
    return sqrtf(dx * dx + dy * dy);
}

/** @brief 检查机器人中心点是否位于膨胀后的自由空间。 */
static uint8_t chassis_nav_point_valid(fp32 x_mm, fp32 y_mm)
{
    uint8_t i;

    if (x_mm < CHASSIS_NAV_CLEARANCE_MM ||
        x_mm > (CHASSIS_NAV_FIELD_WIDTH_MM - CHASSIS_NAV_CLEARANCE_MM) ||
        y_mm > -CHASSIS_NAV_CLEARANCE_MM ||
        y_mm < (-CHASSIS_NAV_FIELD_HEIGHT_MM + CHASSIS_NAV_CLEARANCE_MM))
    {
        return 0U;
    }

    for (i = 0U; i < CHASSIS_NAV_OBSTACLE_COUNT; i++)
    {
        const chassis_nav_rect_t *obstacle = &chassis_nav_obstacles[i];
        if (x_mm > (obstacle->x_min_mm - CHASSIS_NAV_CLEARANCE_MM) &&
            x_mm < (obstacle->x_max_mm + CHASSIS_NAV_CLEARANCE_MM) &&
            y_mm > (obstacle->y_min_mm - CHASSIS_NAV_CLEARANCE_MM) &&
            y_mm < (obstacle->y_max_mm + CHASSIS_NAV_CLEARANCE_MM))
        {
            return 0U;
        }
    }
    return 1U;
}

/** @brief 检查线段是否与膨胀后的矩形障碍物相交。 */
static uint8_t chassis_nav_segment_hits_rect(const chassis_nav_point_t *start,
                                             const chassis_nav_point_t *end,
                                             const chassis_nav_rect_t *obstacle)
{
    fp32 x_min;
    fp32 x_max;
    fp32 y_min;
    fp32 y_max;
    fp32 dx;
    fp32 dy;
    fp32 t_enter = 0.0f;
    fp32 t_exit = 1.0f;
    fp32 t_first;
    fp32 t_second;

    if (start == NULL || end == NULL || obstacle == NULL)
    {
        return 0U;
    }

    x_min = obstacle->x_min_mm - CHASSIS_NAV_CLEARANCE_MM;
    x_max = obstacle->x_max_mm + CHASSIS_NAV_CLEARANCE_MM;
    y_min = obstacle->y_min_mm - CHASSIS_NAV_CLEARANCE_MM;
    y_max = obstacle->y_max_mm + CHASSIS_NAV_CLEARANCE_MM;
    dx = end->x_mm - start->x_mm;
    dy = end->y_mm - start->y_mm;

    if (fabsf(dx) < 0.0001f)
    {
        if (start->x_mm < x_min || start->x_mm > x_max)
        {
            return 0U;
        }
    }
    else
    {
        t_first = (x_min - start->x_mm) / dx;
        t_second = (x_max - start->x_mm) / dx;
        if (t_first > t_second)
        {
            fp32 temporary = t_first;
            t_first = t_second;
            t_second = temporary;
        }
        if (t_first > t_enter)
        {
            t_enter = t_first;
        }
        if (t_second < t_exit)
        {
            t_exit = t_second;
        }
        if (t_enter > t_exit)
        {
            return 0U;
        }
    }

    if (fabsf(dy) < 0.0001f)
    {
        if (start->y_mm < y_min || start->y_mm > y_max)
        {
            return 0U;
        }
    }
    else
    {
        t_first = (y_min - start->y_mm) / dy;
        t_second = (y_max - start->y_mm) / dy;
        if (t_first > t_second)
        {
            fp32 temporary = t_first;
            t_first = t_second;
            t_second = temporary;
        }
        if (t_first > t_enter)
        {
            t_enter = t_first;
        }
        if (t_second < t_exit)
        {
            t_exit = t_second;
        }
        if (t_enter > t_exit)
        {
            return 0U;
        }
    }

    return 1U;
}

/** @brief 精确检查路径线段是否完全位于自由空间。 */
static uint8_t chassis_nav_line_clear(const chassis_nav_point_t *start, const chassis_nav_point_t *end)
{
    uint8_t i;

    if (start == NULL || end == NULL ||
        chassis_nav_point_valid(start->x_mm, start->y_mm) == 0U ||
        chassis_nav_point_valid(end->x_mm, end->y_mm) == 0U)
    {
        return 0U;
    }

    for (i = 0U; i < CHASSIS_NAV_OBSTACLE_COUNT; i++)
    {
        if (chassis_nav_segment_hits_rect(start, end, &chassis_nav_obstacles[i]) != 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

/** @brief 使用更新序号读取一致的里程计快照。 */
static uint8_t chassis_nav_odom_snapshot(const chassis_odometer_t *source, chassis_nav_odom_t *snapshot)
{
    uint8_t attempt;

    if (source == NULL || snapshot == NULL)
    {
        return 0U;
    }

    for (attempt = 0U; attempt < 3U; attempt++)
    {
        uint32_t sequence_before = source->update_sequence;
        uint32_t sequence_after;
        if ((sequence_before & 1U) != 0U)
        {
            continue;
        }
        snapshot->x_mm = source->x_mm;
        snapshot->y_mm = source->y_mm;
        snapshot->yaw_deg = source->yaw_deg;
        snapshot->tick = source->last_update_tick;
        snapshot->valid = source->valid;
        sequence_after = source->update_sequence;
        if (sequence_before == sequence_after && (sequence_after & 1U) == 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

/** @brief 使用更新序号读取一致的导航目标。 */
static uint8_t chassis_nav_target_snapshot(const chassis_navigation_t *navigation, chassis_nav_target_t *target)
{
    uint8_t attempt;

    if (navigation == NULL || target == NULL)
    {
        return 0U;
    }

    for (attempt = 0U; attempt < 3U; attempt++)
    {
        uint32_t sequence_before = navigation->target_sequence;
        uint32_t sequence_after;
        if ((sequence_before & 1U) != 0U)
        {
            continue;
        }
        target->x_mm = navigation->target_x_mm;
        target->y_mm = navigation->target_y_mm;
        target->yaw_deg = navigation->target_yaw_deg;
        target->active = navigation->active;
        sequence_after = navigation->target_sequence;
        if (sequence_before == sequence_after && (sequence_after & 1U) == 0U)
        {
            target->sequence = sequence_after;
            return 1U;
        }
    }
    return 0U;
}

/** @brief 使用更新序号读取一致的地图标定请求。 */
static uint8_t chassis_nav_pose_snapshot(const chassis_navigation_t *navigation, chassis_nav_pose_t *pose)
{
    uint8_t attempt;

    if (navigation == NULL || pose == NULL)
    {
        return 0U;
    }

    for (attempt = 0U; attempt < 3U; attempt++)
    {
        uint32_t sequence_before = navigation->pose_sequence;
        uint32_t sequence_after;
        if ((sequence_before & 1U) != 0U)
        {
            continue;
        }
        pose->x_mm = navigation->requested_x_mm;
        pose->y_mm = navigation->requested_y_mm;
        pose->yaw_deg = navigation->requested_yaw_deg;
        sequence_after = navigation->pose_sequence;
        if (sequence_before == sequence_after && (sequence_after & 1U) == 0U)
        {
            pose->sequence = sequence_after;
            return 1U;
        }
    }
    return 0U;
}

/** @brief 将最新里程计快照转换为地图坐标。 */
static uint8_t chassis_nav_update_pose(chassis_move_t *chassis_move_nav)
{
    chassis_navigation_t *navigation;
    chassis_nav_odom_t odometer;
    chassis_nav_pose_t pose;
    fp32 raw_x_mm;
    fp32 raw_y_mm;
    fp32 raw_yaw_deg;
    fp32 delta_x_mm;
    fp32 delta_y_mm;
    fp32 yaw_offset_rad;
    uint32_t now;

    if (chassis_move_nav == NULL)
    {
        return 0U;
    }
    navigation = &chassis_move_nav->navigation;
    now = HAL_GetTick();
    if (chassis_nav_odom_snapshot(&chassis_move_nav->odometer, &odometer) == 0U ||
        odometer.valid == 0U ||
        (now - odometer.tick) > CHASSIS_ODOMETER_TIMEOUT_MS)
    {
        navigation->odometer_online = 0U;
        return 0U;
    }

    raw_x_mm = odometer.x_mm * CHASSIS_NAV_ODOM_X_SIGN;
    raw_y_mm = odometer.y_mm * CHASSIS_NAV_ODOM_Y_SIGN;
    raw_yaw_deg = chassis_nav_wrap_deg(odometer.yaw_deg * CHASSIS_NAV_ODOM_YAW_SIGN +
                                       CHASSIS_NAV_ODOM_YAW_OFFSET_DEG);

    if (navigation->pose_valid == 0U ||
        navigation->applied_pose_sequence != navigation->pose_sequence)
    {
        if (chassis_nav_pose_snapshot(navigation, &pose) == 0U)
        {
            navigation->odometer_online = 0U;
            return 0U;
        }
        navigation->odom_origin_x_mm = raw_x_mm;
        navigation->odom_origin_y_mm = raw_y_mm;
        navigation->map_origin_x_mm = pose.x_mm;
        navigation->map_origin_y_mm = pose.y_mm;
        navigation->yaw_offset_deg = chassis_nav_wrap_deg(pose.yaw_deg - raw_yaw_deg);
        navigation->applied_pose_sequence = pose.sequence;
        navigation->pose_valid = 1U;
        navigation->replan_required = 1U;
    }

    delta_x_mm = raw_x_mm - navigation->odom_origin_x_mm;
    delta_y_mm = raw_y_mm - navigation->odom_origin_y_mm;
    yaw_offset_rad = navigation->yaw_offset_deg * CHASSIS_NAV_DEG_TO_RAD;
    navigation->map_x_mm = navigation->map_origin_x_mm +
                           cosf(yaw_offset_rad) * delta_x_mm -
                           sinf(yaw_offset_rad) * delta_y_mm;
    navigation->map_y_mm = navigation->map_origin_y_mm +
                           sinf(yaw_offset_rad) * delta_x_mm +
                           cosf(yaw_offset_rad) * delta_y_mm;
    navigation->map_yaw_deg = chassis_nav_wrap_deg(raw_yaw_deg + navigation->yaw_offset_deg);
    navigation->odometer_online = 1U;
    return 1U;
}

/** @brief 在矩形障碍物角点构成的可见图上计算最短路径。 */
static uint8_t chassis_nav_plan(chassis_navigation_t *navigation, const chassis_nav_target_t *target)
{
    chassis_nav_point_t nodes[CHASSIS_NAV_GRAPH_NODE_COUNT];
    fp32 cost[CHASSIS_NAV_GRAPH_NODE_COUNT];
    int8_t previous[CHASSIS_NAV_GRAPH_NODE_COUNT];
    uint8_t visited[CHASSIS_NAV_GRAPH_NODE_COUNT] = {0U};
    uint8_t reverse_path[CHASSIS_NAV_GRAPH_NODE_COUNT];
    uint8_t node_count = 2U;
    uint8_t reverse_count = 0U;
    uint8_t i;
    uint8_t step;
    int8_t current;

    if (navigation == NULL || target == NULL)
    {
        return 0U;
    }

    nodes[0].x_mm = navigation->map_x_mm;
    nodes[0].y_mm = navigation->map_y_mm;
    nodes[1].x_mm = target->x_mm;
    nodes[1].y_mm = target->y_mm;
    if (chassis_nav_point_valid(nodes[0].x_mm, nodes[0].y_mm) == 0U ||
        chassis_nav_point_valid(nodes[1].x_mm, nodes[1].y_mm) == 0U)
    {
        navigation->plan_valid = 0U;
        navigation->planned_target_sequence = target->sequence;
        navigation->replan_required = 0U;
        return 0U;
    }

    for (i = 0U; i < CHASSIS_NAV_OBSTACLE_COUNT; i++)
    {
        const chassis_nav_rect_t *obstacle = &chassis_nav_obstacles[i];
        fp32 x_min = obstacle->x_min_mm - CHASSIS_NAV_CLEARANCE_MM - CHASSIS_NAV_CORNER_MARGIN_MM;
        fp32 x_max = obstacle->x_max_mm + CHASSIS_NAV_CLEARANCE_MM + CHASSIS_NAV_CORNER_MARGIN_MM;
        fp32 y_min = obstacle->y_min_mm - CHASSIS_NAV_CLEARANCE_MM - CHASSIS_NAV_CORNER_MARGIN_MM;
        fp32 y_max = obstacle->y_max_mm + CHASSIS_NAV_CLEARANCE_MM + CHASSIS_NAV_CORNER_MARGIN_MM;
        nodes[node_count++] = (chassis_nav_point_t){x_min, y_min};
        nodes[node_count++] = (chassis_nav_point_t){x_min, y_max};
        nodes[node_count++] = (chassis_nav_point_t){x_max, y_min};
        nodes[node_count++] = (chassis_nav_point_t){x_max, y_max};
    }

    for (i = 0U; i < node_count; i++)
    {
        cost[i] = FLT_MAX;
        previous[i] = -1;
    }
    cost[0] = 0.0f;

    for (step = 0U; step < node_count; step++)
    {
        fp32 best_cost = FLT_MAX;
        int8_t best_node = -1;
        uint8_t j;
        for (i = 0U; i < node_count; i++)
        {
            if (visited[i] == 0U && cost[i] < best_cost)
            {
                best_cost = cost[i];
                best_node = (int8_t)i;
            }
        }
        if (best_node < 0)
        {
            break;
        }
        visited[(uint8_t)best_node] = 1U;
        if (best_node == 1)
        {
            break;
        }
        for (j = 0U; j < node_count; j++)
        {
            fp32 candidate;
            if (visited[j] != 0U ||
                chassis_nav_line_clear(&nodes[(uint8_t)best_node], &nodes[j]) == 0U)
            {
                continue;
            }
            candidate = best_cost + chassis_nav_distance(&nodes[(uint8_t)best_node], &nodes[j]);
            if (candidate < cost[j])
            {
                cost[j] = candidate;
                previous[j] = best_node;
            }
        }
    }

    if (previous[1] < 0)
    {
        navigation->plan_valid = 0U;
        navigation->planned_target_sequence = target->sequence;
        navigation->replan_required = 0U;
        return 0U;
    }

    current = 1;
    while (current >= 0 && reverse_count < CHASSIS_NAV_GRAPH_NODE_COUNT)
    {
        reverse_path[reverse_count++] = (uint8_t)current;
        current = previous[(uint8_t)current];
    }

    navigation->path_length = 0U;
    while (reverse_count > 1U && navigation->path_length < CHASSIS_NAV_MAX_WAYPOINTS)
    {
        reverse_count--;
        navigation->path[navigation->path_length++] = nodes[reverse_path[reverse_count - 1U]];
    }
    navigation->path_index = 0U;
    navigation->plan_valid = (navigation->path_length > 0U) ? 1U : 0U;
    navigation->planned_target_sequence = target->sequence;
    navigation->replan_required = 0U;
    return navigation->plan_valid;
}

void chassis_navigation_init(chassis_move_t *chassis_move_nav)
{
    chassis_navigation_t *navigation;
    uint8_t i;

    if (chassis_move_nav == NULL)
    {
        return;
    }
    navigation = &chassis_move_nav->navigation;
    navigation->target_x_mm = CHASSIS_NAV_DEFAULT_TARGET_X_M * 1000.0f;
    navigation->target_y_mm = CHASSIS_NAV_DEFAULT_TARGET_Y_M * 1000.0f;
    navigation->target_yaw_deg = CHASSIS_NAV_DEFAULT_TARGET_YAW_DEG;
    navigation->requested_x_mm = CHASSIS_NAV_START_X_M * 1000.0f;
    navigation->requested_y_mm = CHASSIS_NAV_START_Y_M * 1000.0f;
    navigation->requested_yaw_deg = CHASSIS_NAV_START_YAW_DEG;
    navigation->target_sequence = 2U;
    navigation->pose_sequence = 2U;
    navigation->planned_target_sequence = 0U;
    navigation->applied_pose_sequence = 0U;
    navigation->active = CHASSIS_NAV_DEFAULT_ENABLE;
    navigation->arrived = 0U;
    navigation->odometer_online = 0U;
    navigation->pose_valid = 0U;
    navigation->plan_valid = 0U;
    navigation->path_length = 0U;
    navigation->path_index = 0U;
    navigation->replan_required = 1U;
    for (i = 0U; i < CHASSIS_NAV_MAX_WAYPOINTS; i++)
    {
        navigation->path[i].x_mm = 0.0f;
        navigation->path[i].y_mm = 0.0f;
    }
}

void chassis_navigation_update(chassis_move_t *chassis_move_nav)
{
    (void)chassis_nav_update_pose(chassis_move_nav);
}

uint8_t chassis_navigation_set_target(fp32 target_x_m, fp32 target_y_m, fp32 target_yaw_deg)
{
    chassis_navigation_t *navigation = &chassis_move.navigation;
    fp32 target_x_mm = target_x_m * 1000.0f;
    fp32 target_y_mm = target_y_m * 1000.0f;

    if (target_x_m != target_x_m || target_y_m != target_y_m ||
        target_yaw_deg != target_yaw_deg ||
        fabsf(target_yaw_deg) > 100000.0f ||
        chassis_nav_point_valid(target_x_mm, target_y_mm) == 0U)
    {
        return 0U;
    }

    navigation->target_sequence++;
    navigation->target_x_mm = target_x_mm;
    navigation->target_y_mm = target_y_mm;
    navigation->target_yaw_deg = chassis_nav_wrap_deg(target_yaw_deg);
    navigation->active = 1U;
    navigation->arrived = 0U;
    navigation->target_sequence++;
    navigation->replan_required = 1U;
    return 1U;
}

uint8_t chassis_navigation_set_pose(fp32 current_x_m, fp32 current_y_m, fp32 current_yaw_deg)
{
    chassis_navigation_t *navigation = &chassis_move.navigation;
    fp32 current_x_mm = current_x_m * 1000.0f;
    fp32 current_y_mm = current_y_m * 1000.0f;

    if (current_x_m != current_x_m || current_y_m != current_y_m ||
        current_yaw_deg != current_yaw_deg ||
        fabsf(current_yaw_deg) > 100000.0f ||
        chassis_nav_point_valid(current_x_mm, current_y_mm) == 0U)
    {
        return 0U;
    }

    navigation->pose_sequence++;
    navigation->requested_x_mm = current_x_mm;
    navigation->requested_y_mm = current_y_mm;
    navigation->requested_yaw_deg = chassis_nav_wrap_deg(current_yaw_deg);
    navigation->pose_sequence++;
    navigation->pose_valid = 0U;
    navigation->replan_required = 1U;
    return 1U;
}

void chassis_navigation_stop(void)
{
    chassis_navigation_t *navigation = &chassis_move.navigation;

    navigation->target_sequence++;
    navigation->active = 0U;
    navigation->arrived = 0U;
    navigation->target_sequence++;
    navigation->plan_valid = 0U;
    navigation->path_length = 0U;
    navigation->path_index = 0U;
}

void chassis_navigation_mode_enter(chassis_move_t *chassis_move_nav)
{
    if (chassis_move_nav == NULL)
    {
        return;
    }
    chassis_move_nav->navigation.replan_required = 1U;
    chassis_move_nav->navigation.arrived = 0U;
}

void chassis_navigation_control(fp32 *vx_body, fp32 *vy_body, fp32 *wz_set, chassis_move_t *chassis_move_nav)
{
    chassis_navigation_t *navigation;
    chassis_nav_target_t target;
    chassis_nav_point_t current;
    chassis_nav_point_t waypoint;
    chassis_nav_point_t final_target;
    fp32 waypoint_dx_mm;
    fp32 waypoint_dy_mm;
    fp32 waypoint_distance_mm;
    fp32 speed_mps;
    fp32 vx_world;
    fp32 vy_world;
    fp32 yaw_rad;

    if (vx_body == NULL || vy_body == NULL || wz_set == NULL || chassis_move_nav == NULL)
    {
        return;
    }
    *vx_body = 0.0f;
    *vy_body = 0.0f;
    *wz_set = 0.0f;
    navigation = &chassis_move_nav->navigation;

    if (chassis_nav_update_pose(chassis_move_nav) == 0U ||
        chassis_nav_target_snapshot(navigation, &target) == 0U)
    {
        navigation->arrived = 0U;
        return;
    }
    if (target.active == 0U)
    {
        navigation->arrived = 0U;
        navigation->plan_valid = 0U;
        chassis_rc_to_control_vector(vx_body, vy_body, chassis_move_nav);
        navigation->error_yaw_deg = chassis_nav_wrap_deg(CHASSIS_NAV_START_YAW_DEG - navigation->map_yaw_deg);
        if (fabsf(navigation->error_yaw_deg) > CHASSIS_NAV_ARRIVE_YAW_DEG)
        {
            *wz_set = chassis_nav_limit(CHASSIS_NAV_YAW_KP *
                                        navigation->error_yaw_deg * CHASSIS_NAV_DEG_TO_RAD,
                                        CHASSIS_NAV_MAX_WZ);
        }
        return;
    }

    current.x_mm = navigation->map_x_mm;
    current.y_mm = navigation->map_y_mm;
    final_target.x_mm = target.x_mm;
    final_target.y_mm = target.y_mm;
    if (navigation->replan_required != 0U ||
        navigation->planned_target_sequence != target.sequence)
    {
        (void)chassis_nav_plan(navigation, &target);
    }
    if (navigation->plan_valid == 0U || navigation->path_length == 0U)
    {
        navigation->arrived = 0U;
        return;
    }

    while ((navigation->path_index + 1U) < navigation->path_length &&
           chassis_nav_line_clear(&current, &navigation->path[navigation->path_index + 1U]) != 0U)
    {
        navigation->path_index++;
    }
    waypoint = navigation->path[navigation->path_index];
    waypoint_distance_mm = chassis_nav_distance(&current, &waypoint);
    if (waypoint_distance_mm <= CHASSIS_NAV_WAYPOINT_RADIUS_MM &&
        (navigation->path_index + 1U) < navigation->path_length)
    {
        navigation->path_index++;
        waypoint = navigation->path[navigation->path_index];
        waypoint_distance_mm = chassis_nav_distance(&current, &waypoint);
    }
    if (chassis_nav_line_clear(&current, &waypoint) == 0U)
    {
        navigation->replan_required = 1U;
        if (chassis_nav_plan(navigation, &target) == 0U)
        {
            navigation->arrived = 0U;
            return;
        }
        waypoint = navigation->path[0];
        waypoint_distance_mm = chassis_nav_distance(&current, &waypoint);
    }

    navigation->error_x_mm = target.x_mm - current.x_mm;
    navigation->error_y_mm = target.y_mm - current.y_mm;
    navigation->error_yaw_deg = chassis_nav_wrap_deg(target.yaw_deg - navigation->map_yaw_deg);
    navigation->distance_mm = chassis_nav_distance(&current, &final_target);
    navigation->arrived = (navigation->distance_mm <= CHASSIS_NAV_ARRIVE_RADIUS_MM &&
                           fabsf(navigation->error_yaw_deg) <= CHASSIS_NAV_ARRIVE_YAW_DEG) ? 1U : 0U;

    if (navigation->distance_mm > CHASSIS_NAV_ARRIVE_RADIUS_MM)
    {
        waypoint_dx_mm = waypoint.x_mm - current.x_mm;
        waypoint_dy_mm = waypoint.y_mm - current.y_mm;
        speed_mps = CHASSIS_NAV_POSITION_KP * waypoint_distance_mm * 0.001f;
        speed_mps = chassis_nav_limit(speed_mps, CHASSIS_NAV_MAX_SPEED);
        if (waypoint_distance_mm > 0.001f)
        {
            vx_world = speed_mps * waypoint_dx_mm / waypoint_distance_mm;
            vy_world = speed_mps * waypoint_dy_mm / waypoint_distance_mm;
            yaw_rad = navigation->map_yaw_deg * CHASSIS_NAV_DEG_TO_RAD;
            *vx_body = cosf(yaw_rad) * vx_world + sinf(yaw_rad) * vy_world;
            *vy_body = -sinf(yaw_rad) * vx_world + cosf(yaw_rad) * vy_world;
        }
    }

    if (fabsf(navigation->error_yaw_deg) > CHASSIS_NAV_ARRIVE_YAW_DEG)
    {
        *wz_set = chassis_nav_limit(CHASSIS_NAV_YAW_KP *
                                    navigation->error_yaw_deg * CHASSIS_NAV_DEG_TO_RAD,
                                    CHASSIS_NAV_MAX_WZ);
    }
}
