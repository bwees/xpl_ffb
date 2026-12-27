package stick

import "github.com/sstallion/go-hid"

func allowSharedAccess() { hid.SetOpenExclusive(false) }
