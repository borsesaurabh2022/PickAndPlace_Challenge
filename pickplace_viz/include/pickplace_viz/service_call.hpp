// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__SERVICE_CALL_HPP_
#define PICKPLACE_VIZ__SERVICE_CALL_HPP_

#include <QMetaObject>
#include <QPointer>
#include <QTimer>

#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"

namespace pickplace_viz {

/**
 * @brief Call a service without blocking the GUI: the answer, or the timeout,
 * is handled in the Qt thread, and not at all once the receiver is gone
 * @param receiver Widget the answer is for
 * @param client Client of the service, its node spun by the caller
 * @param request Request to send
 * @param timeout_ms Longest wait for the answer
 * @param on_answer Called with the response
 * @param on_timeout Called if no answer came in time; a late one is dropped
 */
template <typename ServiceT>
void callService(
    QObject *receiver,
    const typename rclcpp::Client<ServiceT>::SharedPtr &client,
    const typename ServiceT::Request::SharedPtr &request, int timeout_ms,
    std::function<void(const typename ServiceT::Response &)> on_answer,
    std::function<void()> on_timeout) {
  auto done = std::make_shared<bool>(false);
  QPointer<QObject> guard(receiver);
  const auto call = client->async_send_request(
      request, [guard, done, on_answer](
                   typename rclcpp::Client<ServiceT>::SharedFuture future) {
        const auto response = future.get();
        if (!guard) {
          return;
        }
        QMetaObject::invokeMethod(
            guard,
            [guard, done, on_answer, response] {
              if (guard && !*done) {
                *done = true;
                on_answer(*response);
              }
            },
            Qt::QueuedConnection);
      });
  const auto request_id = call.request_id;
  QTimer::singleShot(timeout_ms, receiver,
                     [done, client, request_id, on_timeout] {
                       if (!*done) {
                         *done = true;
                         client->remove_pending_request(request_id);
                         on_timeout();
                       }
                     });
}

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__SERVICE_CALL_HPP_
