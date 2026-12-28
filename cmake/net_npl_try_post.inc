/* 只允许普通任务在非临界区调用。消息负载由调用者持有，事件仅是可合并的唤醒。 */
bool net_npl_eventq_try_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
    if (!evq || !evq->eventq || !ev || !ev->event || in_isr() ||
        !npl_eventq_sync || xSemaphoreTakeRecursive(npl_eventq_sync, 0) != pdTRUE) {
        return false;
    }
    struct ble_npl_eventq_freertos *queue = evq->eventq;
    struct ble_npl_event_freertos *event = ev->event;
    bool posted = true;
    if (!npl_eventq_queued_claim(event)) {
        posted = xQueueSendToBack(queue->q, &ev, 0) == pdPASS;
        if (!posted) {
            npl_eventq_queued_set_task(event, false);
        }
    }
    npl_eventq_unlock(true);
    return posted;
}
