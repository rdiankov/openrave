#!/usr/bin/env python
# -*- coding: utf-8 -*-
# Copyright (C) 2010 Rosen Diankov (rosen.diankov@gmail.com)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#     http://www.apache.org/licenses/LICENSE-2.0
# 
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
from openravepy import *
from numpy import *
from optparse import OptionParser
import os
import subprocess
import shutil
from six import ensure_str
from openravepy.misc import mkdir_recursive

def getsvnurl(dirname):
    # TODO check source/plugins.rst output and give proper string
    return dirname

def GetPluginName(filename):
    dirname,libname = os.path.split(filename)
    pluginname = os.path.splitext(libname)[0]
    if pluginname.startswith('lib'):
        pluginname = pluginname[3:]
    return pluginname

if __name__ == "__main__":
    parser = OptionParser(description='Builds an rst file of the interfaces provided')
    parser.add_option('--outdir',action="store",type='string',dest='outdir',default='en',
                      help='Output directory to write all interfaces reStructuredText files to, the root file is interfaces.rst (default=%default).')
    (options, args) = parser.parse_args()
    interfacesdir = 'interface_types'
    try:
        # have to clean the directory since cached files can get in the way
        shutil.rmtree(os.path.join(options.outdir,interfacesdir))
    except OSError:
        pass
    env=Environment()
    try:
        plugininfo=RaveGetPluginInfo()
        text="""
---------------
Interface Types
---------------
"""
        # str() of an enum member differs between bindings, and 'probleminstance' is an alias of 'module'
        interfacetypenames = {type: name for name, type in enum_to_dict(InterfaceType).items() if name != 'probleminstance'}
        interfaceinfo = {}
        for type in interfacetypenames:
            interfaceinfo[type] = []
        for filename,info in plugininfo:
            dirname,libname = os.path.split(filename)
            pluginname = GetPluginName(filename)
            for type,names in info.interfacenames:
                for name in names:
                    print(name)
                    interface = RaveCreateInterface(env,type,name)
                    if interface is None:
                        print('failed to create %r %s'%(type,name))
                    else:
                        ititle = name + ' - ' + pluginname
                        itext = '.. _%s-%s:\n\n'%(interfacetypenames[type],name.lower())
                        itext += ititle + '\n' + '-'*len(ititle) + '\n\n'
                        itext += ':Type: :ref:`interface-%s`\n\n'%(interfacetypenames[type])
                        itext += ':Plugin: :ref:`plugin-%s`\n\n'%(pluginname)
                        itext += interface.GetDescription() + '\n\n'
                        try:
                            commandtext = interface.SendCommand('help label %s-%s-'%(interfacetypenames[type],name.lower()))
                            if commandtext is not None:
                                itext +=  ensure_str(commandtext)
                        except (openrave_exception,RuntimeError) as e:
                            print(e)
                        interfaceinfo[type].append([name,pluginname,itext])
                        interface = None # destroy
        
        sortedtypes = list(interfaceinfo.keys())
        sortedtypes.sort(key=lambda x: interfacetypenames[x])
        for type in sortedtypes:
            descs = interfaceinfo[type]
            # sort by interface name (lowercase)
            descs.sort(key = lambda x: x[0].lower())
            typename = interfacetypenames[type]
            typedir = os.path.join(options.outdir,interfacesdir,typename)
            mkdir_recursive(typedir)
            text += '.. _interface-%s:\n\n'%typename # link
            text += typename + '\n' + '-'*len(typename) + '\n.. toctree::\n  :maxdepth: 1\n  \n'
            for name,pluginname,itext in descs:
                text += '  ' + interfacesdir + '/' + typename + '/' + name.lower() + '\n'
                interfacefile = os.path.join(typedir,name.lower()+'.rst')
                with open(interfacefile,'w') as f:
                    f.write(itext)
            text += '\n\n'
        text += """
"""
        mkdir_recursive(options.outdir)
        with open(os.path.join(options.outdir,'interface_types.rst'),'w') as f:
            f.write(text)

        coreplugins = {}
        corepluginsdir = '../plugins'
        for filename in os.listdir(corepluginsdir):
            fullfilename = os.path.join(corepluginsdir,filename)
            if os.path.isdir(fullfilename):
                #outstat=os.popen('svn stat -v --depth empty %s'%fullfilename,'r').read()
                #revision = outstat.split()[1]
                coreplugins[filename] = ('',getsvnurl(fullfilename))
        text = """
-------
Plugins
-------
"""
        # sort plugins by root name
        plugininfo.sort(key=lambda x: GetPluginName(x[0]))
        for filename,info in plugininfo:
            dirname,libname = os.path.split(filename)
            pluginname = GetPluginName(filename)
            print(pluginname)
            text += '.. _plugin-%s:\n\n'%pluginname # link
            text += pluginname + '\n' + '-'*len(pluginname) + '\n\n'
            text += 'Offers: '
            for type,names in info.interfacenames:
                for name in names:
                    text += ':ref:`%s:%s <%s-%s>` '%(interfacetypenames[type],name,interfacetypenames[type],name.lower())
            text += '\n\n'
            text += 'OpenRAVE Version: %s\n\n'%info.version
            if pluginname in coreplugins:
                revision,url = coreplugins[pluginname]
                text += 'Core Plugin: Last updated r%s\n\nURL: %s'%(revision,url)
            else:
                url=getsvnurl(os.path.join(dirname,'..'))
                if url is not None:
                    text += 'URL: '+url
            text += '\n\n'
        with open(os.path.join(options.outdir,'plugins.rst'),'w') as f:
            f.write(text)
    finally:
        env.Destroy()
        RaveDestroy()
