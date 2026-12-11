pipeline {
    agent { label 'windows' }

    stages {
        stage('Build STM32 Debug') {
            steps {
                bitbucketStatusNotify(buildState: 'INPROGRESS')
                bat '05_Jenkins/Build_STM32.bat Debug'
            }
        }
        stage('Build STM32 Release') {
            steps {
                bat '05_Jenkins/Build_STM32.bat Release'
            }
        }
        stage('Build VS Debug') {
            steps {
                bat '05_Jenkins/Build_VS.bat Debug'
            }
        }
        stage('Build VS Release') {
            steps {
                bat '05_Jenkins/Build_VS.bat Release'
            }
        }
        stage('Unit Tests Debug') {
            steps {
                bat '05_Jenkins/Unit_Tests.bat Debug'
            }
        }
        stage('Unit Tests Release') {
            steps {
                bat '05_Jenkins/Unit_Tests.bat Release'
            }
        }
        stage('Octave Script Tests') {
            when {
                    anyOf {
                        branch 'release/oss-internal'
                        branch 'release/oss-public'
                        changeRequest()
                }
             }
            steps {
                bat '05_Jenkins/Octave_Script_Test.bat script_testImuMonitor'
                bat '05_Jenkins/Octave_Script_Test.bat script_testBarometerMonitor'
                bat '05_Jenkins/Octave_Script_Test.bat script_testBahrsFilter'
                bat '05_Jenkins/Octave_Script_Test.bat script_bahrsSystemSimulation'
            }
        }
    }
    post { 
        success { 
            bitbucketStatusNotify(buildState: 'SUCCESSFUL')
        }
        failure { 
            bitbucketStatusNotify(buildState: 'FAILED')
        }
    }
}