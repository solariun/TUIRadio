#!/usr/bin/env python3
# Extracts JS8Call's JSC dictionary (the word table the JS8 data frames are
# compressed with) into the two plain-text files under data/js8/ that
# tools/js8-jscgen.cpp builds into the program (build/gen/Js8JscData.cpp):
#
#   jsc_words.txt  JSC::map, one word per line in JSC index order (line N is
#                  index N-1).  Bytes are Latin-1; '\\' and every byte below
#                  0x20, 0x7F or above are written as \\ and \xHH, so the file
#                  is ASCII (in jsc_index.txt a space is \x20 too).  A word
#                  whose stored size differs from its length carries it after
#                  a tab: "\tM7" (JSC::map's size), "\tL6" (JSC::list's).
#   jsc_index.txt  "prefix CHAR COUNT INDEX" lines: JSC::prefix, in order;
#                  "list POSITION INDEX" lines: the JSC::list entries that are
#                  not in place in the rule below.
#
# JSC::list (the lookup order) is every word in descending byte order, with the
# "list" exceptions put back at their positions (ascending): this script checks
# that the rule gives JS8Call's list exactly before writing anything.
#
# Source: JS8Call (GPL-3.0-or-later, (C) 2018 Jordan Sherer KN4CRD),
# jsc_map.cpp and jsc_list.cpp; only the table data is taken.  Read as text,
# never compiled or run.
#
# usage: tools/js8-jsc-extract.py JS8CALL_SOURCE_DIR OUT_DIR
import os, re, sys


def parse_c_string(s):
    # s is a C string literal with its quotes; returns its bytes (Latin-1).
    assert s[0] == '"' and s[-1] == '"'
    i, out, body = 0, bytearray(), s[1:-1]
    simple = {'n': 10, 't': 9, 'r': 13, '\\': 92, '"': 34, "'": 39, 'a': 7, '?': 63}
    while i < len(body):
        c = body[i]
        if c != '\\':
            out.extend(c.encode('latin-1'))
            i += 1
            continue
        e = body[i + 1]
        if e == 'x':
            j = i + 2
            while j < len(body) and body[j] in '0123456789abcdefABCDEF':
                j += 1
            out.append(int(body[i + 2:j], 16) & 0xFF)
            i = j
        elif e in '01234567':
            j = i + 1
            while j < i + 4 and j < len(body) and body[j] in '01234567':
                j += 1
            out.append(int(body[i + 1:j], 8) & 0xFF)
            i = j
        else:
            out.append(simple[e])
            i += 2
    return bytes(out)


ENTRY = re.compile(r'\{\s*("(?:[^"\\]|\\.)*")\s*(?:/\*.*?\*/)?\s*,\s*(\d+)\s*,\s*(\d+)\s*\}')


def table(text, name):
    start = text.index(name)
    body = text[text.index('{', start) + 1:text.index('};', start)]
    return [(parse_c_string(m.group(1)), int(m.group(2)), int(m.group(3))) for m in ENTRY.finditer(body)]


def escape(b, space=False):
    out = []
    for x in b:
        if x == 0x5C:
            out.append('\\\\')
        elif x < 0x20 or x >= 0x7F or (space and x == 0x20):
            out.append('\\x%02X' % x)
        else:
            out.append(chr(x))
    return ''.join(out)


def descending_with_exceptions(words, exceptions):
    # The rule tools/js8-jscgen.cpp applies (exceptions: [(position, index)]).
    placed = set(i for _, i in exceptions)
    rest = sorted((i for i in range(len(words)) if i not in placed), key=lambda i: words[i], reverse=True)
    for pos, i in sorted(exceptions):
        rest.insert(pos, i)
    return rest


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: js8-jsc-extract.py JS8CALL_SOURCE_DIR OUT_DIR")
    src, out = sys.argv[1], sys.argv[2]
    mp = table(open(os.path.join(src, 'jsc_map.cpp'), encoding='latin-1').read(), 'JSC::map[')
    lt = open(os.path.join(src, 'jsc_list.cpp'), encoding='latin-1').read()
    li = table(lt, 'JSC::list[')
    pf = table(lt, 'JSC::prefix[')
    if len(mp) != 262144 or len(li) != 262144 or len(pf) != 103:
        sys.exit("unexpected table sizes %d %d %d" % (len(mp), len(li), len(pf)))
    if any(r[2] != k for k, r in enumerate(mp)):
        sys.exit("JSC::map is not in index order")
    words = [r[0] for r in mp]
    if len(set(words)) != len(words) or any(len(w) == 0 or 0 in w for w in words):
        sys.exit("JSC::map has duplicate, empty or NUL words")
    listsize = {}
    for r in li:
        if r[0] != words[r[2]]:
            sys.exit("JSC::list entry does not match JSC::map: %r" % (r,))
        listsize[r[2]] = r[1]
    if len(listsize) != len(words):
        sys.exit("JSC::list is not a permutation of JSC::map")
    if any(len(r[0]) != 1 for r in pf):
        sys.exit("JSC::prefix has a multi-character entry")

    # The entries out of descending order: everything off a longest descending run.
    import bisect

    class Desc(object):
        __slots__ = ('b',)

        def __init__(self, b):
            self.b = b

        def __lt__(self, o):
            return self.b > o.b

    tails, tails_at, prev = [], [], [-1] * len(li)
    for k, r in enumerate(li):
        key = Desc(r[0])
        p = bisect.bisect_left(tails, key)
        if p == len(tails):
            tails.append(key)
            tails_at.append(k)
        else:
            tails[p] = key
            tails_at[p] = k
        prev[k] = tails_at[p - 1] if p > 0 else -1
    keep, k = set(), tails_at[-1]
    while k != -1:
        keep.add(k)
        k = prev[k]
    exceptions = [(p, li[p][2]) for p in range(len(li)) if p not in keep]
    if descending_with_exceptions(words, exceptions) != [r[2] for r in li]:
        sys.exit("the descending-order rule does not rebuild JSC::list")

    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'jsc_words.txt'), 'w', encoding='ascii', newline='\n') as f:
        for k, r in enumerate(mp):
            line = escape(r[0])
            if r[1] != len(r[0]):
                line += '\tM%d' % r[1]
            if listsize[k] != len(r[0]):
                line += '\tL%d' % listsize[k]
            f.write(line + '\n')
    with open(os.path.join(out, 'jsc_index.txt'), 'w', encoding='ascii', newline='\n') as f:
        for r in pf:
            f.write('prefix %s %d %d\n' % (escape(r[0], True), r[1], r[2]))
        for pos, i in exceptions:
            f.write('list %d %d\n' % (pos, i))
    print("%d words, %d prefixes, %d list exceptions" % (len(words), len(pf), len(exceptions)))


if __name__ == '__main__':
    main()
