"""Natural-language order parser (LLM, grounded in perception).

    /order_text (std_msgs/String)  e.g. "I want something sweet and a salty snack"
        -> /detect_items           which items are on the shelf right now?
        -> LLM (OpenAI-compatible API, e.g. local Ollama) picks item names as JSON
        -> validate against the catalogue and the detected items
        -> /order (retail_interfaces/Order)  -> orchestrator executes it

The LLM only decides WHAT to pick; motion stays in the deterministic orchestrator.
If the LLM is unavailable (no Ollama / no key / timeout), a keyword matcher is used,
so the node always works.

LLM settings (parameters, or environment variables LLM_BASE_URL, LLM_MODEL, LLM_API_KEY):
    llm_base_url  default http://localhost:11434/v1   (Ollama)
    llm_model     default qwen2.5:1.5b
"""
import json
import os
import re
import threading
import time
import urllib.request

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from retail_interfaces.msg import Order, OrderStatus
from retail_interfaces.srv import DetectItems

DEFAULT_ITEMS = ['can', 'chips', 'chocolate', 'gift', 'soap']


class OrderParser(Node):
    def __init__(self):
        super().__init__('order_parser')
        p = self.declare_parameter
        self.use_llm = p('use_llm', True).value
        self.base_url = os.environ.get('LLM_BASE_URL', p('llm_base_url', 'http://localhost:11434/v1').value)
        self.model = os.environ.get('LLM_MODEL', p('llm_model', 'qwen2.5:1.5b').value)
        self.api_key = os.environ.get('LLM_API_KEY', os.environ.get('OPENAI_API_KEY', 'ollama'))
        self.timeout = p('llm_timeout', 60.0).value
        self.detect_timeout = p('detect_timeout', 10.0).value
        self.next_id = p('first_order_id', 1000).value

        names = list(p('item_names', DEFAULT_ITEMS).value)
        self.catalogue = {}
        for n in names:
            desc = p(f'{n}.description', n).value
            kws = list(p(f'{n}.keywords', [n]).value)
            self.catalogue[n] = {'description': desc, 'keywords': [k.lower() for k in kws]}

        cb = ReentrantCallbackGroup()
        self.create_subscription(String, 'order_text', self.on_text, 10, callback_group=cb)
        self.order_pub = self.create_publisher(Order, 'order', 10)
        self.status_pub = self.create_publisher(OrderStatus, 'order_status', 10)
        self.detect_client = self.create_client(DetectItems, 'detect_items', callback_group=cb)
        mode = f'LLM {self.model} @ {self.base_url}' if self.use_llm else 'keywords only'
        self.get_logger().info(f'Order parser ready ({mode}). Send text on /order_text')

    # ------------------------------------------------------------------
    def on_text(self, msg):
        # run in a thread: LLM and service calls can take a few seconds
        threading.Thread(target=self.process_text, args=(msg.data,), daemon=True).start()

    def process_text(self, text):
        oid = self.next_id
        self.next_id += 1
        self.get_logger().info(f'[text order {oid}] "{text}"')

        available = self.available_items()
        self.get_logger().info(f'[text order {oid}] on shelf: {available}')

        items, source, reason = [], 'keywords', ''
        if self.use_llm:
            try:
                items, reason = self.ask_llm(text, available)
                source = 'llm'
            except Exception as e:
                self.get_logger().warn(f'LLM unavailable ({e}); using keyword matching')
        if source == 'keywords':
            items = self.keyword_match(text, available)

        # validate: known, on the shelf, no duplicates, keep order
        valid = []
        for n in items:
            if n in available and n not in valid:
                valid.append(n)

        if not valid:
            msg = f'no matching items on the shelf for "{text}"'
            self.get_logger().warn(f'[text order {oid}] {msg}')
            s = OrderStatus(order_id=oid, state='FAILED', message=msg)
            self.status_pub.publish(s)
            return

        order = Order(order_id=oid, items=valid, text=text)
        self.order_pub.publish(order)
        self.get_logger().info(f'[text order {oid}] -> {valid} (via {source}) {reason}')

    # ------------------------------------------------------------------
    def available_items(self):
        """Items currently detected on the shelf (falls back to the whole catalogue)."""
        if not self.detect_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('/detect_items not available; offering the whole catalogue')
            return list(self.catalogue)
        future = self.detect_client.call_async(DetectItems.Request(names=[]))
        start = time.time()
        while not future.done() and time.time() - start < self.detect_timeout:
            time.sleep(0.05)
        if not future.done() or future.result() is None:
            return list(self.catalogue)
        found = [it.name for it in future.result().items if it.name in self.catalogue]
        return found or list(self.catalogue)

    def ask_llm(self, text, available):
        catalogue_lines = '\n'.join(f'- {n}: {self.catalogue[n]["description"]}' for n in available)
        system = ('You are the order interpreter for a retail picking robot. '
                  'Choose which items to pick for the customer request. '
                  'Only use item names from the list. Reply with JSON only, in the form '
                  '{"items": ["name", ...], "reason": "short explanation"}. '
                  'If nothing fits, reply {"items": [], "reason": "..."}.')
        user = f'Items on the shelf:\n{catalogue_lines}\n\nCustomer request: "{text}"'
        body = {
            'model': self.model,
            'temperature': 0,
            'messages': [{'role': 'system', 'content': system},
                         {'role': 'user', 'content': user}],
            'response_format': {'type': 'json_object'},
        }
        req = urllib.request.Request(
            self.base_url.rstrip('/') + '/chat/completions',
            data=json.dumps(body).encode(),
            headers={'Content-Type': 'application/json',
                     'Authorization': f'Bearer {self.api_key}'})
        with urllib.request.urlopen(req, timeout=self.timeout) as r:
            content = json.loads(r.read())['choices'][0]['message']['content']
        match = re.search(r'\{.*\}', content, re.S)               # tolerate extra text
        data = json.loads(match.group(0) if match else content)
        items = [str(n).strip().lower() for n in data.get('items', [])]
        return items, data.get('reason', '')

    def keyword_match(self, text, available):
        words = set(re.findall(r'[a-z]+', text.lower()))
        return [n for n in available if words & set(self.catalogue[n]['keywords'])]


def main():
    rclpy.init()
    node = OrderParser()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()