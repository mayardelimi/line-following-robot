#!/usr/bin/env python3
import getpass
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'dashboard'))
from auth import hash_password 

first = getpass.getpass('Dashboard password: ')
if len(first) < 8:
    sys.exit('Use at least 8 characters.')
if getpass.getpass('Again: ') != first:
    sys.exit('The two passwords differ.')
print(f"DASHBOARD_PASSWORD_HASH='{hash_password(first)}'")
