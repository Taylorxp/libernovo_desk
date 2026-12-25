/**
 * @file sys_notify.h
 * @brief 声明静态事件发布、请求响应和定时发布接口。
 */
#ifndef OD2_SYS_NOTIFY_H
#define OD2_SYS_NOTIFY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sys_notify_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 系统通知组件的固定资源边界。 */
enum {
    SYS_NOTIFY_MAX_PAYLOAD_BYTES = 96,
    SYS_NOTIFY_ISR_MAX_PAYLOAD_BYTES = 16,
};

/** @brief 系统通知接口结果。 */
typedef enum {
    SYS_NOTIFY_RESULT_OK = 0,
    SYS_NOTIFY_RESULT_INVALID_ARGUMENT,
    SYS_NOTIFY_RESULT_INVALID_CONTEXT,
    SYS_NOTIFY_RESULT_INVALID_STATE,
    SYS_NOTIFY_RESULT_NO_MESSAGE_SLOT,
    SYS_NOTIFY_RESULT_NO_TRANSACTION_SLOT,
    SYS_NOTIFY_RESULT_NO_TIMER_SLOT,
    SYS_NOTIFY_RESULT_QUEUE_FULL,
    SYS_NOTIFY_RESULT_TARGET_UNAVAILABLE,
    SYS_NOTIFY_RESULT_TIMEOUT,
    SYS_NOTIFY_RESULT_RESOURCE_ERROR,
} sys_notify_result_t;

/** @brief 消息的投递语义。 */
typedef enum {
    SYS_NOTIFY_DELIVERY_PUBLISH = 0,
    SYS_NOTIFY_DELIVERY_REQUEST,
    SYS_NOTIFY_DELIVERY_RESPONSE,
} sys_notify_delivery_t;

/** @brief 点对点请求的最终结果。 */
typedef enum {
    SYS_NOTIFY_RESPONSE_OK = 0,
    SYS_NOTIFY_RESPONSE_REJECTED,
    SYS_NOTIFY_RESPONSE_DELIVERY_FAILED,
    SYS_NOTIFY_RESPONSE_TIMEOUT,
    SYS_NOTIFY_RESPONSE_CANCELLED,
} sys_notify_response_status_t;

/** @brief 定时发布模式。 */
typedef enum {
    SYS_NOTIFY_TIMER_ONCE = 0,
    SYS_NOTIFY_TIMER_PERIODIC,
} sys_notify_timer_mode_t;

/** @brief 订阅者队列中的只读消息及内部引用令牌。 */
typedef struct {
    sys_notify_delivery_t delivery;                 /**< 发布、请求或响应语义。 */
    sys_notify_event_key_t event_key;               /**< 全局唯一复合事件键。 */
    sys_notify_component_id_t source_component;     /**< 消息来源组件。 */
    sys_notify_component_id_t target_component;     /**< 点对点目标组件，广播时为 NONE。 */
    uint32_t transaction_id;                        /**< 非零点对点事务编号。 */
    bool is_response_required;                      /**< 请求是否要求异步响应。 */
    uint32_t response_timeout_ms;                   /**< 响应超时，单位为毫秒。 */
    sys_notify_response_status_t response_status;   /**< 响应消息的最终状态。 */
    const void* payload;                            /**< 只读载荷，回调返回后失效。 */
    size_t payload_length;                          /**< 载荷长度，单位为字节。 */
    uint16_t slot_index;                            /**< 框架内部消息槽索引。 */
    uint32_t generation;                            /**< 框架内部防陈旧令牌代次。 */
    TickType_t created_tick;                        /**< 框架内部消息创建时刻。 */
} sys_notify_message_t;

/** @brief 组件事件回调接收的只读事件。 */
typedef struct {
    sys_notify_delivery_t delivery;             /**< 发布或请求语义。 */
    sys_notify_event_key_t event_key;           /**< 全局唯一复合事件键。 */
    sys_notify_component_id_t source_component; /**< 事件来源组件。 */
    sys_notify_component_id_t target_component; /**< 点对点目标组件，广播时为 NONE。 */
    uint32_t transaction_id;                    /**< 请求事务编号，广播时为零。 */
    bool is_response_required;                  /**< 请求是否要求异步响应。 */
    uint32_t response_timeout_ms;               /**< 响应超时，单位为毫秒。 */
    const void* payload;                        /**< 只读载荷，仅在回调期间有效。 */
    size_t payload_length;                      /**< 载荷长度，单位为字节。 */
} sys_notify_event_t;

/** @brief 请求完成回调接收的只读响应。 */
typedef struct {
    sys_notify_event_key_t event_key;         /**< 原始请求使用的事件键。 */
    uint32_t transaction_id;                  /**< 原始请求事务编号。 */
    sys_notify_response_status_t status;      /**< 请求最终状态。 */
    const void* payload;                      /**< 只读响应载荷，仅在回调期间有效。 */
    size_t payload_length;                    /**< 响应载荷长度，单位为字节。 */
} sys_notify_response_t;

/**
 * @brief 在订阅组件任务中执行的事件回调。
 * @param[in] event 仅在回调期间有效的只读事件。
 * @param[in] user_context 订阅时登记的调用方上下文。
 */
typedef void (*sys_notify_event_callback_t)(const sys_notify_event_t* event, void* user_context);

/**
 * @brief 在请求组件任务中执行的请求完成回调。
 * @param[in] response 仅在回调期间有效的只读响应。
 * @param[in] user_context 发起请求时登记的调用方上下文。
 */
typedef void (*sys_notify_response_callback_t)(const sys_notify_response_t* response, void* user_context);

/** @brief 一项事件订阅关系。 */
typedef struct {
    sys_notify_event_key_t event_key;                       /**< 需要接收的事件键。 */
    sys_notify_component_id_t subscriber_component;         /**< 拥有回调任务的订阅组件。 */
    sys_notify_event_callback_t callback;                    /**< 在订阅组件任务中执行的回调。 */
    void* user_context;                                     /**< 原样传回回调的上下文。 */
} sys_notify_subscription_t;

/** @brief 一项广播发布请求。 */
typedef struct {
    sys_notify_event_key_t event_key;               /**< 待广播事件键。 */
    sys_notify_component_id_t source_component;     /**< 发布组件。 */
    const void* payload;                            /**< 发布期间读取的载荷。 */
    size_t payload_length;                          /**< 载荷长度，单位为字节。 */
} sys_notify_publish_t;

/** @brief 一项点对点请求。 */
typedef struct {
    sys_notify_event_key_t event_key;                       /**< 目标组件订阅的事件键。 */
    sys_notify_component_id_t source_component;             /**< 发起请求的组件。 */
    sys_notify_component_id_t target_component;             /**< 唯一接收请求的组件。 */
    bool is_response_required;                              /**< 是否建立响应事务。 */
    uint32_t timeout_ms;                                    /**< 响应超时，单位为毫秒。 */
    const void* payload;                                    /**< 请求期间读取的载荷。 */
    size_t payload_length;                                  /**< 载荷长度，单位为字节。 */
    sys_notify_response_callback_t response_callback;        /**< 请求组件任务中的完成回调。 */
    void* user_context;                                     /**< 原样传回完成回调的上下文。 */
} sys_notify_request_t;

/** @brief 目标组件对点对点请求的响应。 */
typedef struct {
    sys_notify_component_id_t responder_component; /**< 响应组件，必须等于请求目标。 */
    uint32_t transaction_id;                       /**< 待完成的非零事务编号。 */
    sys_notify_response_status_t status;            /**< 请求最终状态。 */
    const void* payload;                            /**< 响应期间读取的载荷。 */
    size_t payload_length;                          /**< 响应载荷长度，单位为字节。 */
} sys_notify_respond_t;

/** @brief ISR 中发布的小型广播事件。 */
typedef struct {
    sys_notify_publish_t publish;                 /**< 不超过 ISR 上限的广播内容。 */
    BaseType_t* higher_priority_task_woken;       /**< 可选的 ISR 任务唤醒输出地址。 */
} sys_notify_isr_publish_t;

/** @brief 定时发布配置，载荷在创建成功前完成复制。 */
typedef struct {
    sys_notify_publish_t publish;       /**< 创建时复制的广播内容。 */
    sys_notify_timer_mode_t mode;       /**< 单次或循环发布模式。 */
    uint32_t initial_delay_ms;          /**< 启动后的首次延迟，单位为毫秒。 */
    uint32_t period_ms;                 /**< 循环周期，单次模式忽略。 */
} sys_notify_timer_config_t;

/** @brief 定时发布槽位句柄。 */
typedef struct {
    uint16_t slot_index; /**< 框架内部定时器槽索引。 */
    uint32_t generation; /**< 框架内部防陈旧句柄代次。 */
} sys_notify_timer_handle_t;

/** @brief 发布、投递、事务和定时器累计统计。 */
typedef struct {
    uint32_t published_count;             /**< 已接受的发布和请求数量。 */
    uint32_t delivered_count;             /**< 已进入组件队列的消息数量。 */
    uint32_t no_slot_drop_count;           /**< 消息池耗尽次数。 */
    uint32_t ingress_full_drop_count;      /**< Broker 入口队列满次数。 */
    uint32_t subscriber_full_drop_count;   /**< 组件队列满次数。 */
    uint32_t unbound_drop_count;           /**< 没有订阅路由或组件队列的次数。 */
    uint32_t request_timeout_count;        /**< 点对点请求超时次数。 */
    uint32_t timer_publish_count;          /**< 定时器实际发布次数。 */
    uint32_t timer_missed_count;           /**< 定时器周期错过次数。 */
    uint32_t ingress_high_water;           /**< Broker 入口队列最高深度。 */
    uint32_t subscriber_high_water;        /**< 任一组件队列最高深度。 */
    uint32_t maximum_processing_latency_ms; /**< 发布到回调开始的最大毫秒数。 */
} sys_notify_statistics_t;

/**
 * @brief 启动静态 Broker 队列和分发任务。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，资源创建失败返回对应错误。
 */
sys_notify_result_t sys_notify_start(void);

/**
 * @brief 将组件绑定到由组件持有的消息队列。
 * @param[in] component_id 需要接收回调消息的组件标识。
 * @param[in] target_queue 元素类型必须为 `sys_notify_message_t` 的稳定队列。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，参数或状态无效时返回对应错误。
 */
sys_notify_result_t sys_notify_bind_queue(sys_notify_component_id_t component_id, QueueHandle_t target_queue);

/**
 * @brief 注册一项组件事件订阅和对应回调。
 * @param[in] subscription 在系统生命周期内复制保存的订阅配置。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，重复订阅或资源耗尽时返回对应错误。
 */
sys_notify_result_t sys_notify_subscribe(const sys_notify_subscription_t* subscription);

/**
 * @brief 删除一项尚未进入运行阶段的组件事件订阅。
 * @param[in] event_key 待删除订阅的复合事件键。
 * @param[in] subscriber_component 订阅组件标识。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，订阅不存在时返回参数错误。
 */
sys_notify_result_t sys_notify_unsubscribe(sys_notify_event_key_t event_key,
                                           sys_notify_component_id_t subscriber_component);

/**
 * @brief 解除没有待处理消息的组件队列绑定。
 * @param[in] component_id 待解除绑定的组件标识。
 * @param[in] target_queue 当前绑定且已经为空的组件队列。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，队列非空或绑定不匹配时返回对应错误。
 */
sys_notify_result_t sys_notify_unbind_queue(sys_notify_component_id_t component_id, QueueHandle_t target_queue);

/**
 * @brief 广播一项事件，并在存在订阅者时于返回前复制载荷。
 * @param[in] publish 事件键、来源和只读载荷。
 * @return 成功表示框架已接受事实；无订阅时仅计数，其余消息的投递结果通过统计观察。
 */
sys_notify_result_t sys_notify_publish(const sys_notify_publish_t* publish);

/**
 * @brief 从 ISR 广播一项小型事件并在返回前复制载荷。
 * @param[in,out] request 小型事件及可选的高优先级任务唤醒标记。
 * @return 成功仅表示进入 Broker，调用上下文或容量无效时返回对应错误。
 */
sys_notify_result_t sys_notify_publish_from_isr(const sys_notify_isr_publish_t* request);

/**
 * @brief 向指定组件异步发送请求。
 * @param[in] request 目标、响应策略和只读载荷。
 * @param[out] transaction_id 可选的事务编号输出，未要求响应时写入零。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，无目标或资源不足时返回对应错误。
 */
sys_notify_result_t sys_notify_request(const sys_notify_request_t* request, uint32_t* transaction_id);

/**
 * @brief 响应当前组件已收到的点对点请求。
 * @param[in] response 响应方、事务编号、状态和可选载荷。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，身份或事务无效时返回对应错误。
 */
sys_notify_result_t sys_notify_respond(const sys_notify_respond_t* response);

/**
 * @brief 在组件任务中等待并分发一项消息到已注册回调。
 * @param[in] component_id 当前任务所属组件。
 * @param[in] timeout_ticks 队列等待时间，单位为 FreeRTOS tick。
 * @return 回调完成返回 `SYS_NOTIFY_RESULT_OK`，超时或路由失效时返回对应错误。
 */
sys_notify_result_t sys_notify_process_next(sys_notify_component_id_t component_id, TickType_t timeout_ticks);

/**
 * @brief 创建一项静态单次或循环定时发布配置。
 * @param[in] config 发布内容、模式和时间参数，载荷在返回前完成复制。
 * @param[out] timer_handle 成功后写入定时器句柄。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，配置无效或槽位耗尽时返回对应错误。
 */
sys_notify_result_t sys_notify_timer_create(const sys_notify_timer_config_t* config,
                                            sys_notify_timer_handle_t* timer_handle);

/**
 * @brief 启动或重新启动一项尚无待处理消息的定时发布。
 * @param[in] timer_handle 已创建且没有消息在途的定时器句柄。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，句柄或状态无效时返回对应错误。
 */
sys_notify_result_t sys_notify_timer_start(sys_notify_timer_handle_t timer_handle);

/**
 * @brief 停止后续定时发布，已经投递的消息不撤回。
 * @param[in] timer_handle 已创建的定时器句柄。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，句柄无效时返回对应错误。
 */
sys_notify_result_t sys_notify_timer_stop(sys_notify_timer_handle_t timer_handle);

/**
 * @brief 删除一项已停止且没有待处理消息的定时发布。
 * @param[in] timer_handle 已停止且没有消息在途的定时器句柄。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，句柄或状态无效时返回对应错误。
 */
sys_notify_result_t sys_notify_timer_delete(sys_notify_timer_handle_t timer_handle);

/**
 * @brief 释放一项订阅者消息的固定消息池引用。
 * @param[in,out] message 待释放消息，成功后内部令牌和载荷指针被清空。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，消息令牌无效时返回参数错误。
 */
sys_notify_result_t sys_notify_message_release(sys_notify_message_t* message);

/**
 * @brief 读取当前累计统计值。
 * @param[out] statistics 线程安全复制的累计统计输出地址。
 * @return 成功返回 `SYS_NOTIFY_RESULT_OK`，参数或上下文无效时返回对应错误。
 */
sys_notify_result_t sys_notify_get_statistics(sys_notify_statistics_t* statistics);

#ifdef __cplusplus
}
#endif

#endif /* OD2_SYS_NOTIFY_H */
