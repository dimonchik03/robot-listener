"""Bounded JSONL logs. Playback acknowledgements are delivery, not proof of hearing."""
import json
import logging
import time
from datetime import datetime, timezone
from logging.handlers import RotatingFileHandler
from pathlib import Path


class EventLog:
    def __init__(self, directory, clock=time.monotonic):
        self.clock = clock
        self.error = ''
        self.handler = None
        try:
            Path(directory).mkdir(parents=True, exist_ok=True)
            self.handler = RotatingFileHandler(
                Path(directory) / 'feedback.jsonl', maxBytes=10 * 1024 * 1024,
                backupCount=3, encoding='utf-8')
            self.handler.setFormatter(logging.Formatter('%(message)s'))
        except OSError as exc:
            self.error = str(exc)

    def __call__(self, kind, **fields):
        record = {'kind': kind, 'backend_monotonic_s': self.clock(),
                  'utc': datetime.now(timezone.utc).isoformat(), **fields}
        if self.handler:
            try:
                self.handler.emit(logging.LogRecord('feedback', logging.INFO, '', 0,
                                                    json.dumps(record, ensure_ascii=False), (), None))
            except (OSError, ValueError) as exc:
                self.error = str(exc)
        return record

    def close(self):
        if self.handler:
            self.handler.close()
