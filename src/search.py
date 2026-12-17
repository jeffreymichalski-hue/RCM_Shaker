"""One small rule for every search box in A2 RCM Shaker's lists (the tests on the Test page, the signals on the Monitor page):
every word typed must appear somewhere in the item, in any order, in either case; a part of a word matches; "quoted words" match as a phrase.
No Tk here, so it is tested headless (simulation/test_search.py).
"""
import re
from typing import List


def terms(query: str) -> List[str]:
    """The words (and "quoted phrases") of a search, lower case."""
    return [(m.group(1) or m.group(2)).lower() for m in re.finditer(r'"([^"]+)"|(\S+)', query or "") if (m.group(1) or m.group(2)).strip()]


def matches(query: str, *texts: str) -> bool:
    """True when every term of the query is found in the texts (an empty query matches everything)."""
    ts = terms(query)
    if not ts:
        return True
    hay = " ".join(str(t) for t in texts).lower()
    return all(t in hay for t in ts)
