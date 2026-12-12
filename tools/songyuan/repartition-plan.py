#!/usr/bin/env python3
"""Plan replacement of terminal 32GiB unixnu with darwin16/data32/nvram32MiB; never access a device."""
import argparse,hashlib,importlib.util,json,struct
from pathlib import Path
spec=importlib.util.spec_from_file_location('gpt',Path(__file__).resolve().parents[1]/'userdata-dual-carve.py');g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
BS=4096
GIB=1<<30

def plan(directory):
 head=(directory/'gpt-head.bin').read_bytes();tail=(directory/'gpt-tail.bin').read_bytes()
 if len(head)!=8*BS or len(tail)!=8*BS:raise ValueError('requires exact 8-block GPT head/tail')
 disk=g.header_of(tail[7*BS:])['my']+1
 ok,ph,bh,entries=g.check('original GPT',head,tail,disk,same=False)
 if not ok:raise ValueError('invalid original GPT')
 used=[i for i,e in enumerate(entries) if e['type'].int]
 def unique(name):
  ids=[i for i in used if entries[i]['name']==name]
  if len(ids)!=1:raise ValueError('requires exactly one '+name)
  return ids[0]
 u,x=unique('userdata'),unique('unixnu');ud,old=entries[u],entries[x]
 if any(e['name'] in ('darwin','darwin_var','darwin_nvram') for e in entries):raise ValueError('target names already exist')
 if ph['entry_size']!=128 or bh['entry_size']!=128:raise ValueError('requires standard GPT entries')
 if ud['last']+1!=old['first'] or (old['last']-old['first']+1)*BS!=32*GIB:raise ValueError('requires adjacent userdata and exact 32GiB unixnu')
 if any(entries[i]['last']>old['last'] for i in used):raise ValueError('unixnu is not terminal')
 slots=[x]+[i for i,e in enumerate(entries) if not e['type'].int and i>max(used)][:2]
 if len(slots)!=3:raise ValueError('two free slots after unixnu required')
 root_blocks=16*GIB//BS;data_blocks=32*GIB//BS;nv_blocks=(32<<20)//BS
 end=old['last']+1;nv_start=end-nv_blocks;data_start=nv_start-data_blocks;root_start=data_start-root_blocks
 if root_start%256 or root_start<=ud['first']:raise ValueError('unaligned or insufficient geometry')
 sb=(directory/'userdata-meta-before.bin').read_bytes()[1024:2048]
 if len(sb)!=1024 or struct.unpack_from('<I',sb)[0]!=0xf2f52010 or struct.unpack_from('<I',sb,16)[0]!=12:raise ValueError('invalid 4K F2FS superblock')
 per_seg=1<<struct.unpack_from('<I',sb,20)[0];blocks=struct.unpack_from('<Q',sb,36)[0];main=struct.unpack_from('<I',sb,68)[0]
 cut=old['first']-root_start;target=struct.unpack_from('<I',sb,92)[0]+(main-cut//per_seg)*per_seg
 if cut%per_seg or target<=0 or main<=cut//per_seg or blocks>ud['last']-ud['first']+1:raise ValueError('invalid F2FS shrink geometry')
 if ud['first']+target>root_start:raise ValueError('filesystem exceeds new partition')
 ranges=sorted((e['first'],e['last']) for i,e in enumerate(entries) if e['type'].int and i not in (u,x))
 if any(a>z or a<ph['first_usable'] or z>ph['last_usable'] for a,z in ranges) or any(ranges[i][1]>=ranges[i+1][0] for i in range(len(ranges)-1)):raise ValueError('invalid existing partition ranges')
 if any(z>=ud['first'] for a,z in ranges):raise ValueError('unexpected partition after/beside userdata')
 definitions=[('darwin',g.APFS_CONTAINER,root_start,data_start-1),('darwin_var',g.APFS_CONTAINER,data_start,nv_start-1),('darwin_nvram',g.NVRAM_TYPE,nv_start,end-1)]
 tables=[]
 # Preserve differing backup attributes byte-for-byte for all unrelated partitions.
 for blob,h,base in [(head,ph,0),(tail,bh,disk-8)]:
  raw,_,_=g.entries_of(blob,h,base);table=bytearray(raw);es=h['entry_size'];struct.pack_into('<Q',table,u*es+40,root_start-1)
  tables.append(table)
 # Use identical newly generated GUIDs in both GPT copies.
 for slot,(name,kind,start,last) in zip(slots,definitions):
  entry=g.new_entry(ph['entry_size'],kind,start,last,name)
  for table in tables:table[slot*ph['entry_size']:(slot+1)*ph['entry_size']]=entry
 changed=g.write_tables(str(directory),head,tail,ph,bh,disk,*map(bytes,tables),{u,*slots},'replacement GPT')
 summary={'device_access':False,'disk_blocks':disk,'block_size':BS,'original_head_sha256':hashlib.sha256(head).hexdigest(),'original_tail_sha256':hashlib.sha256(tail).hexdigest(),'remove':'unixnu','userdata':{'slot':u,'node':'sda'+str(u+1),'first_lba':ud['first'],'last_lba':root_start-1,'f2fs_before_blocks':blocks,'f2fs_target_blocks':target,'f2fs_expected_superblock_blocks':blocks-cut,'f2fs_expected_main_segments':main-cut//per_seg,'f2fs_segments_removed':cut//per_seg},'partitions':[{'slot':slot,'node':'sda'+str(slot+1),'name':item[0],'first_lba':item[2],'last_lba':item[3],'bytes':(item[3]-item[2]+1)*BS} for slot,item in zip(slots,definitions)],'backup_changed_blocks':changed,'requires_full_unixnu_backup':True,'writes_performed':False}
 (directory/'repartition-plan.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2));return summary
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args();plan(a.directory)
