"""Submit sequential delivery commands through the unchanged SDK client."""

import time

from x2_arm.command_client import CppCommandClient


class CommandClient(CppCommandClient):
    def _execute(self, message, cancel_requested):
        # The SDK server publishes the terminal result before clearing its busy
        # flag. A rejected goal has not moved hardware and can be submitted again.
        for attempt in range(3):
            if cancel_requested():
                raise InterruptedError('command stream canceled before submission')
            try:
                return super()._execute(message, cancel_requested)
            except RuntimeError as error:
                if (
                    str(error) != 'C++ command publisher rejected the command stream'
                    or attempt == 2
                ):
                    raise
                began = time.monotonic()
                self.node.wait(
                    lambda: cancel_requested() or time.monotonic() - began >= 0.01,
                    'command publisher completion',
                    0.5,
                )
