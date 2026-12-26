"""Owner-class capability limits for the task API.

The task API is shared by Fiber, AGI, OpenFactory and operators. A policy names
which capabilities each owner class may submit; it never authenticates an
owner (the transport does that) and it never grants disarm -- safety stops are
the supervisor's path, not a task.

A missing policy file allows every capability: the gateway then behaves as it
did before the policy existed. A file that is present but malformed refuses
startup, so a typo cannot silently widen authority.
"""

from __future__ import annotations

from pathlib import Path

import yaml

CAPABILITIES = ('navigate', 'explore', 'search', 'skill', 'reach', 'gripper', 'arm_jog', 'capture')


class AuthorityPolicy:
    """Capabilities permitted to each owner class."""

    def __init__(self, classes: dict[str, set[str]] | None = None) -> None:
        self._classes = classes or {}

    @classmethod
    def load(cls, path: str | Path | None) -> AuthorityPolicy:
        if not path:
            return cls()
        file = Path(path).expanduser()
        if not file.is_file():
            return cls()
        document = yaml.safe_load(file.read_text(encoding='utf-8')) or {}
        if not isinstance(document, dict) or set(document) - {'classes'}:
            raise ValueError('authority policy has an unsupported shape')
        classes = document.get('classes') or {}
        if not isinstance(classes, dict):
            raise ValueError('authority policy classes must be a mapping')
        parsed: dict[str, set[str]] = {}
        for name, entry in classes.items():
            if not isinstance(name, str) or not isinstance(entry, dict):
                raise ValueError('each authority class is a named mapping')
            allowed = entry.get('capabilities')
            if not isinstance(allowed, list) or not allowed:
                raise ValueError(f'authority class {name} requires a capabilities list')
            if any(capability != '*' and capability not in CAPABILITIES for capability in allowed):
                raise ValueError(f'authority class {name} names an unknown capability')
            parsed[name] = set(CAPABILITIES) if '*' in allowed else set(allowed)
        return cls(parsed)

    def allows(self, owner: str, capability: str) -> bool:
        """Whether this owner class may submit the capability.

        An owner string is ``<class>/<id>``; an unknown class is unrestricted,
        because the policy is an explicit limit for the classes it names, not a
        registry every integration must be added to.
        """
        owner_class = str(owner).split('/', 1)[0].split(':', 1)[0]
        if capability == 'arm_jog' and owner_class != 'operator':
            return False
        if not self._classes:
            return True
        allowed = self._classes.get(owner_class)
        return True if allowed is None else capability in allowed

    def classes(self) -> dict[str, list[str]]:
        return {name: sorted(capability for capability in allowed if self.allows(name, capability))
                for name, allowed in sorted(self._classes.items())}


__all__ = ['AuthorityPolicy', 'CAPABILITIES']