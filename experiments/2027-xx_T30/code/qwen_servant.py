#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""qwen_servant.py -- local bridge that dispatches mechanical chores to the
A3D-E servant seat (qwen4-35B-A3B, non-voting, not a panel member).

Architecture role
-----------------
panel (DeepSeek-V4.1-Flash lead + Kimi/MiniMax/GLM voting seats)
    -> writes the chore spec and the acceptance check
servant (qwen4-35b-a3b-compact, local endpoint)
    -> produces the mechanical artifact (script / extraction / batch)
lead
    -> verifies the artifact before any use (servant output is untrusted)

Endpoint is OpenAI-compatible: http://127.0.0.1:47831/v1
The key is taken from QWEN_API_KEY, else from the DSH credential store refs.

Usage
-----
  python _cache/qwen_servant.py --prompt "say OK"
  python _cache/qwen_servant.py --prompt-file spec.md --context-file a.csv --out out.txt
  python _cache/qwen_servant.py --prompt-file spec.md --fence       # first ``` block only
  python _cache/qwen_servant.py --prompt "..." --json              # machine summary

Every call appends one line to _cache/qwen_servant_log.jsonl with objective
metrics (latency, tokens, reasoning tokens, fence extraction, note) so the
panel can decide whether the seat earns its keep.
"""

import argparse
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URL = "http://127.0.0.1:47831/v1"
DEFAULT_MODEL = "qwen4-35b-a3b-compact"
LOG_PATH = os.path.join(HERE, "qwen_servant_log.jsonl")
CRED_PATHS = [
    os.path.expanduser(r"~\.dsh\.credentials.yaml"),
    os.path.expanduser(r"~/.dsh/.credentials.yaml"),
]


def read_api_key():
    key = os.environ.get("QWEN_API_KEY")
    if key:
        return key.strip()
    for path in CRED_PATHS:
        try:
            with open(path, "r", encoding="utf-8") as handle:
                text = handle.read()
        except OSError:
            continue
        match = re.search(r"^\s*QWEN_API_KEY:\s*(\S+)\s*$", text, re.M)
        if match:
            return match.group(1).strip()
    raise SystemExit(
        "QWEN_API_KEY not found (set the env var or add it to the DSH credential store)"
    )


def read_text(path):
    with open(path, "r", encoding="utf-8") as handle:
        return handle.read()


def extract_fence(text):
    """Return the first fenced code block, or None."""
    match = re.search(r"```[a-zA-Z0-9_+-]*\r?\n(.*?)```", text, re.S)
    return match.group(1).rstrip() + "\n" if match else None


def chat(url, model, key, messages, max_tokens, temperature, timeout, retries):
    payload = {
        "model": model,
        "messages": messages,
        "max_tokens": max_tokens,
        "temperature": temperature,
    }
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    endpoint = url.rstrip("/") + "/chat/completions"
    last = None
    for attempt in range(1, retries + 1):
        request = urllib.request.Request(
            endpoint,
            data=body,
            headers={
                "Content-Type": "application/json",
                "Authorization": "Bearer " + key,
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return json.loads(response.read().decode("utf-8"))
        except (urllib.error.URLError, OSError) as error:
            last = error
            if attempt < retries:
                time.sleep(2 * attempt)
    raise SystemExit("request failed after %d attempts: %s" % (retries, last))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Dispatch a chore to the qwen servant seat.")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--prompt", help="chore text")
    source.add_argument("--prompt-file", help="file holding the chore text")
    parser.add_argument("--context-file", action="append", default=[],
                        help="file whose contents are appended to the user message (repeatable)")
    parser.add_argument("--system", default=None, help="optional system prompt")
    parser.add_argument("--url", default=DEFAULT_URL)
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--max-tokens", type=int, default=4096)
    parser.add_argument("--temperature", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--retries", type=int, default=2)
    parser.add_argument("--out", default=None, help="write the answer (or fence) to this file")
    parser.add_argument("--fence", action="store_true",
                        help="emit only the first fenced code block")
    parser.add_argument("--json", dest="as_json", action="store_true",
                        help="print a JSON summary instead of the raw answer")
    parser.add_argument("--note", default="", help="free-text note stored in the log line")
    args = parser.parse_args(argv)

    chore = args.prompt if args.prompt is not None else read_text(args.prompt_file)
    user_parts = [chore.strip()]
    for path in args.context_file:
        user_parts.append("\n<context path=\"%s\">\n%s\n</context>" % (path, read_text(path)))
    messages = []
    if args.system:
        messages.append({"role": "system", "content": args.system})
    messages.append({"role": "user", "content": "\n".join(user_parts)})

    started = time.time()
    reply = chat(args.url, args.model, read_api_key(), messages,
                 args.max_tokens, args.temperature, args.timeout, args.retries)
    elapsed_ms = int((time.time() - started) * 1000)

    choice = (reply.get("choices") or [{}])[0]
    message = choice.get("message") or {}
    content = message.get("content") or ""
    reasoning = message.get("reasoning_content") or ""
    fence = extract_fence(content)
    answer = fence if (args.fence and fence) else content
    if args.fence and not fence:
        print("[warn] --fence requested but no fenced block found; emitting raw answer",
              file=sys.stderr)
    usage = reply.get("usage") or {}

    if args.out:
        with open(args.out, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(answer if answer.endswith("\n") else answer + "\n")

    record = {
        "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "model": args.model,
        "latency_ms": elapsed_ms,
        "prompt_tokens": usage.get("prompt_tokens"),
        "completion_tokens": usage.get("completion_tokens"),
        "reasoning_tokens": (usage.get("completion_tokens_details") or {}).get("reasoning_tokens"),
        "finish_reason": choice.get("finish_reason"),
        "answer_chars": len(content),
        "fence_found": fence is not None,
        "fence_chars": len(fence or ""),
        "out": args.out,
        "note": args.note,
    }
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
    except OSError as error:
        print("[warn] could not append log line: %s" % error, file=sys.stderr)

    if args.as_json:
        summary = dict(record)
        summary["content"] = content
        summary["reasoning"] = reasoning
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        if not answer.strip():
            print("[warn] empty answer (reasoning_tokens=%s, finish=%s)"
                  % (record["reasoning_tokens"], record["finish_reason"]), file=sys.stderr)
        sys.stdout.write(answer if answer.endswith("\n") else answer + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
