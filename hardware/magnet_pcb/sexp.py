"""Minimal s-expression reader/writer for KiCad files (no third-party deps: this
runs inside the KiCad flatpak's python, which has no pip).

A node is a python list; atoms are str. Quoted strings come back as Q(str) so
the writer can re-quote exactly what was quoted.
"""


class Q(str):
    """A string that was quoted in the source (and is written back quoted)."""


def parse(text):
    stack, cur, i, n = [], [], 0, len(text)
    while i < n:
        c = text[i]
        if c == "(":
            stack.append(cur)
            cur = []
            i += 1
        elif c == ")":
            done = cur
            cur = stack.pop()
            cur.append(done)
            i += 1
        elif c == '"':
            j, buf = i + 1, []
            while text[j] != '"':
                if text[j] == "\\":
                    buf.append(text[j:j + 2])
                    j += 2
                else:
                    buf.append(text[j])
                    j += 1
            cur.append(Q("".join(buf)))
            i = j + 1
        elif c.isspace():
            i += 1
        else:
            j = i
            while j < n and not text[j].isspace() and text[j] not in '()"':
                j += 1
            cur.append(text[i:j])
            i = j
    return cur[0]


def dump(node, indent=0):
    if not isinstance(node, list):
        if isinstance(node, Q):
            return '"' + node + '"'
        return str(node)
    flat = all(not isinstance(x, list) for x in node)
    if flat:
        return "(" + " ".join(dump(x) for x in node) + ")"
    pad = "\t" * (indent + 1)
    head = [dump(x) for x in node if not isinstance(x, list)]
    out = "(" + " ".join(head)
    for x in node:
        if isinstance(x, list):
            out += "\n" + pad + dump(x, indent + 1)
    return out + "\n" + "\t" * indent + ")"


def find(node, key):
    """Children of `node` whose head is `key`."""
    return [x for x in node if isinstance(x, list) and x and x[0] == key]


def first(node, key):
    r = find(node, key)
    return r[0] if r else None
