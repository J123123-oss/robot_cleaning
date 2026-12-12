"""Keep ROS 2 launch subprocess output UTF-8 decoding state across chunks."""

from __future__ import annotations

import codecs
import importlib
import io
import os
from typing import Any, Callable


def _decoder(self: Any, stream: str):
    attr = f"_codex_utf8_{stream}_decoder"
    value = getattr(self, attr, None)
    if value is None:
        value = codecs.getincrementaldecoder("utf-8")("replace")
        setattr(self, attr, value)
    return value


def _decode(self: Any, event: Any, stream: str) -> str:
    text = event.text
    if isinstance(text, str):
        return text
    return _decoder(self, stream).decode(text, final=False)


def _write_lines(text: str, buffer: io.TextIOBase, logger: Any, output_format: str, action: Any) -> None:
    if buffer.closed:
        logger.info(output_format.format(line=text, this=action))
        return

    buffer.write(text)
    buffer.seek(0)
    last_line = None
    for line in buffer:
        if line.endswith(os.linesep):
            logger.info(output_format.format(line=line[:-len(os.linesep)], this=action))
        else:
            last_line = line
            break
    buffer.seek(0)
    buffer.truncate(0)
    if last_line is not None:
        buffer.write(last_line)


def _write_cached(text: str, buffer: io.TextIOBase, logger: Any, output_format: str, action: Any) -> None:
    last_cursor = buffer.tell()
    buffer.seek(0, os.SEEK_END)
    buffer.write(text)
    buffer.seek(last_cursor)
    new_cursor = last_cursor
    for line in buffer:
        if not line.endswith(os.linesep):
            break
        new_cursor = buffer.tell()
        logger.info(output_format.format(line=line[:-len(os.linesep)], this=action))
    buffer.seek(new_cursor)


def _flush_decoder_tails(self: Any) -> None:
    for stream, buffer_name in (("stdout", "_ExecuteLocal__stdout_buffer"),
                                ("stderr", "_ExecuteLocal__stderr_buffer")):
        decoder = getattr(self, f"_codex_utf8_{stream}_decoder", None)
        if decoder is None:
            continue
        tail = decoder.decode(b"", final=True)
        if tail:
            getattr(self, buffer_name).write(tail)
        setattr(self, f"_codex_utf8_{stream}_decoder", None)


def install() -> bool:
    """Patch the ROS 2 launch process handlers once in the current interpreter."""
    module = importlib.import_module("launch.actions.execute_local")
    action = module.ExecuteLocal
    marker = "_codex_incremental_utf8_installed"
    if getattr(action, marker, False):
        return False

    def on_output(self, event, buffer, logger):
        stream = "stdout" if buffer is getattr(self, "_ExecuteLocal__stdout_buffer") else "stderr"
        _write_lines(
            _decode(self, event, stream),
            buffer,
            logger,
            self._ExecuteLocal__output_format,
            self,
        )

    def on_cached_output(self, event, buffer, logger):
        stream = "stdout" if buffer is getattr(self, "_ExecuteLocal__stdout_buffer") else "stderr"
        _write_cached(
            _decode(self, event, stream),
            buffer,
            logger,
            self._ExecuteLocal__output_format,
            self,
        )

    original_flush = action._ExecuteLocal__flush_buffers
    original_cached_flush = action._ExecuteLocal__flush_cached_buffers

    def flush(self, event, context):
        _flush_decoder_tails(self)
        return original_flush(self, event, context)

    def flush_cached(self, event, context):
        _flush_decoder_tails(self)
        return original_cached_flush(self, event, context)

    action._ExecuteLocal__on_process_output = on_output
    action._ExecuteLocal__on_process_output_cached = on_cached_output
    action._ExecuteLocal__flush_buffers = flush
    action._ExecuteLocal__flush_cached_buffers = flush_cached
    setattr(action, marker, True)
    return True
